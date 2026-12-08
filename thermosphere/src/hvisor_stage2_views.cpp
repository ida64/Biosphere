/*
 * Copyright (c) Atmosphère-NX
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms and conditions of the GNU General Public License,
 * version 2, as published by the Free Software Foundation.
 *
 * This program is distributed in the hope it will be useful, but WITHOUT
 * ANY WARRANTY; without even the implied warranty of MERCHANTABILITY or
 * FITNESS FOR A PARTICULAR PURPOSE.  See the GNU General Public License for
 * more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#include "hvisor_stage2_views.hpp"
#include "hvisor_boot_profile.hpp"
#include "hvisor_core_context.hpp"
#include "hvisor_guest.hpp"
#include "hvisor_synchronization.hpp"
#include "cpu/hvisor_cpu_instructions.hpp"
#include "cpu/hvisor_cpu_mmu.hpp"
#include "cpu/hvisor_cpu_sysreg_general.hpp"
#include "platform/hvisor_platform.hpp"

#include <atomic>
#include <mutex>

namespace ams::hvisor {

    namespace {

        using namespace cpu;

        constexpr size_t MaxViews = 2;
        constexpr u64 VmidShift = 48, FirstVmid = 0x80;
        constexpr u64 OutputAddressMask = MASK2L(47, 12);
        constexpr u64 EntryTypeMask = 3;
        constexpr size_t EntriesPerTable = 0x1000 / sizeof(u64);
        constexpr size_t L1Entries = BITL(platform::Stage2AddressSpaceSize - 30);

        struct View {
            std::atomic<Stage2Views::State> state;
            u32 pid;
            uintptr_t va;
            u64 pattern;
            uintptr_t ipa;
            u64 vttbr;
        };

        // A view's tables: its own down to the page's (the others are the primary guest's), and the page
        struct alignas(0x1000) ViewMemory {
            u64 l1[EntriesPerTable];
            u64 l2[EntriesPerTable];
            u64 l3[EntriesPerTable];
            u64 page[EntriesPerTable];
        };

        constinit View g_views[MaxViews] = {};
        // Lost with deep sleep like the primary guest's tables, as views are (see Reset)
        TEMPORARY ViewMemory g_viewMemory[MaxViews];
        Spinlock g_lock;
        constinit std::atomic<bool> g_active = false;
        // What each core runs the primary guest with: a view's tables, or 0 for its own
        constinit u64 g_coreVttbr[MAX_CORE] = {};

        bool IsPrimaryRunning()
        {
            return currentCoreCtx->GetCurrentVCpu()->GetGuest().IsPrimary();
        }

        // The table an entry of the primary guest's (level 1 or 2) leads to, as a table of ours: a copy of its table,
        // or its block in pieces
        bool FillNextLevel(u64 *table, u64 entry, u32 level)
        {
            switch (entry & EntryTypeMask) {
                case MMU_ENTRY_TABLE: {
                    const u64 *source = platform::GetPrimaryStage2Table(entry & OutputAddressMask);
                    if (source == nullptr) {
                        return false;
                    }
                    std::memcpy(table, source, sizeof(u64) * EntriesPerTable);
                    return true;
                }
                case MMU_ENTRY_BLOCK: {
                    const u64 attribs = entry & ~(OutputAddressMask | EntryTypeMask);
                    const uintptr_t base = entry & OutputAddressMask;
                    const size_t childSize = level == 1 ? BITL(21) : BITL(12);
                    const u64 childType = level == 1 ? MMU_ENTRY_BLOCK : MMU_ENTRY_PAGE;
                    for (size_t i = 0; i < EntriesPerTable; i++) {
                        table[i] = (base + i * childSize) | attribs | childType;
                    }
                    return true;
                }
                default:
                    return false;
            }
        }

        // This core, the process just switched to: its page found, the view made
        void MakeView(View &view, ViewMemory &memory, u32 index)
        {
            const u64 guestPar = THERMOSPHERE_GET_SYSREG(par_el1);
            __asm__ __volatile__ ("at s1e0r, %0" :: "r"(view.va) : "memory");
            isb();
            const u64 par = THERMOSPHERE_GET_SYSREG(par_el1);
            THERMOSPHERE_SET_SYSREG(par_el1, guestPar);
            if ((par & PAR_F) != 0) {
                DEBUG("EL2: stage 2 views: view %u: 0x%lx isn't mapped in process %u (PAR 0x%lx)\n", index, view.va, view.pid, par);
                view.state.store(Stage2Views::State_Failed, std::memory_order_release);
                return;
            }
            const uintptr_t ipa = par & OutputAddressMask;

            const u64 *primaryL1 = platform::GetPrimaryStage2Table(Guest::GetPrimary().GetVttbr() & OutputAddressMask);
            const size_t i1 = ipa >> 30, i2 = (ipa >> 21) % EntriesPerTable, i3 = (ipa >> 12) % EntriesPerTable;
            bool made = primaryL1 != nullptr && i1 < L1Entries;
            if (made) {
                std::memcpy(memory.l1, primaryL1, sizeof(u64) * L1Entries);
                made = FillNextLevel(memory.l2, memory.l1[i1], 1);
            }
            if (made) {
                memory.l1[i1] = Va2Pa(memory.l2) | MMU_ENTRY_TABLE;
                made = FillNextLevel(memory.l3, memory.l2[i2], 2);
            }
            if (made) {
                memory.l2[i2] = Va2Pa(memory.l3) | MMU_ENTRY_TABLE;
                made = (memory.l3[i3] & EntryTypeMask) == MMU_ENTRY_PAGE;
            }
            if (!made) {
                DEBUG("EL2: stage 2 views: view %u: IPA 0x%lx can't be remapped\n", index, ipa);
                view.state.store(Stage2Views::State_Failed, std::memory_order_release);
                return;
            }
            for (u64 &word : memory.page) {
                word = view.pattern;
            }
            memory.l3[i3] = Va2Pa(memory.page) | (memory.l3[i3] & ~(OutputAddressMask | EntryTypeMask)) | MMU_ENTRY_PAGE;
            dsb();

            view.ipa = ipa;
            view.vttbr = Va2Pa(memory.l1) | ((FirstVmid + index) << VmidShift);

            // Whatever the TLBs still hold for this VMID (a view before this one) goes
            THERMOSPHERE_SET_SYSREG(vttbr_el2, view.vttbr);
            isb();
            __asm__ __volatile__ ("tlbi vmalls12e1is" ::: "memory");
            dsb();
            isb();

            view.state.store(Stage2Views::State_Active, std::memory_order_release);
            DEBUG(
                "EL2: stage 2 views: view %u (VMID 0x%lx) for process %u: VA 0x%lx, IPA 0x%lx, now at PA 0x%lx\n", index,
                FirstVmid + index, view.pid, view.va, ipa, Va2Pa(memory.page)
            );
        }

        // The kernel switched to process pid (CONTEXTIDR_EL1 written) on this core
        void SwitchTo(u32 pid)
        {
            u64 vttbr = 0;
            for (u32 i = 0; i < MaxViews; i++) {
                View &view = g_views[i];
                Stage2Views::State state = view.state.load(std::memory_order_acquire);
                if (state == Stage2Views::State_None || view.pid != pid) {
                    continue;
                }
                if (state == Stage2Views::State_Pending) {
                    std::scoped_lock lk{g_lock};
                    if (view.state.load(std::memory_order_relaxed) == Stage2Views::State_Pending) {
                        MakeView(view, g_viewMemory[i], i);
                    }
                    state = view.state.load(std::memory_order_relaxed);
                }
                if (state == Stage2Views::State_Active) {
                    vttbr = view.vttbr;
                }
                break;
            }

            g_coreVttbr[currentCoreCtx->GetCoreId()] = vttbr;
            const u64 wanted = vttbr != 0 ? vttbr : Guest::GetPrimary().GetVttbr();
            if (THERMOSPHERE_GET_SYSREG(vttbr_el2) != wanted) {
                THERMOSPHERE_SET_SYSREG(vttbr_el2, wanted);
                isb();
            }
        }

        constexpr bool IsTlbMaintenance(u32 normalizedIss)
        {
            // sys #op1, c8, ... (op0 = 1, CRn = 8)
            return ((normalizedIss >> 20) & 3) == 1 && ((normalizedIss >> 10) & 0xF) == 8;
        }

        void DoTlbMaintenance(u32 normalizedIss, u64 arg)
        {
            switch (normalizedIss) {
                case EncodeSysregIss({1, 0, 8, 3, 0}): __asm__ __volatile__ ("tlbi vmalle1is" ::: "memory"); break;
                case EncodeSysregIss({1, 0, 8, 3, 1}): __asm__ __volatile__ ("tlbi vae1is, %0" :: "r"(arg) : "memory"); break;
                case EncodeSysregIss({1, 0, 8, 3, 2}): __asm__ __volatile__ ("tlbi aside1is, %0" :: "r"(arg) : "memory"); break;
                case EncodeSysregIss({1, 0, 8, 3, 3}): __asm__ __volatile__ ("tlbi vaae1is, %0" :: "r"(arg) : "memory"); break;
                case EncodeSysregIss({1, 0, 8, 3, 5}): __asm__ __volatile__ ("tlbi vale1is, %0" :: "r"(arg) : "memory"); break;
                case EncodeSysregIss({1, 0, 8, 3, 7}): __asm__ __volatile__ ("tlbi vaale1is, %0" :: "r"(arg) : "memory"); break;
                case EncodeSysregIss({1, 0, 8, 7, 0}): __asm__ __volatile__ ("tlbi vmalle1" ::: "memory"); break;
                case EncodeSysregIss({1, 0, 8, 7, 1}): __asm__ __volatile__ ("tlbi vae1, %0" :: "r"(arg) : "memory"); break;
                case EncodeSysregIss({1, 0, 8, 7, 2}): __asm__ __volatile__ ("tlbi aside1, %0" :: "r"(arg) : "memory"); break;
                case EncodeSysregIss({1, 0, 8, 7, 3}): __asm__ __volatile__ ("tlbi vaae1, %0" :: "r"(arg) : "memory"); break;
                case EncodeSysregIss({1, 0, 8, 7, 5}): __asm__ __volatile__ ("tlbi vale1, %0" :: "r"(arg) : "memory"); break;
                case EncodeSysregIss({1, 0, 8, 7, 7}): __asm__ __volatile__ ("tlbi vaale1, %0" :: "r"(arg) : "memory"); break;
                // Anything else: everything of this VMID's, which covers it
                default: __asm__ __volatile__ ("tlbi vmalle1is" ::: "memory"); break;
            }
        }

        // The kernel's TLB maintenance, for the primary guest's VMID and every view's
        void ReplayTlbMaintenance(u32 normalizedIss, u64 arg)
        {
            DoTlbMaintenance(normalizedIss, arg);
            if (IsPrimaryRunning()) {
                const u64 current = THERMOSPHERE_GET_SYSREG(vttbr_el2);
                auto replay = [&](u64 vttbr) {
                    if (vttbr != current) {
                        THERMOSPHERE_SET_SYSREG(vttbr_el2, vttbr);
                        isb();
                        DoTlbMaintenance(normalizedIss, arg);
                    }
                };
                replay(Guest::GetPrimary().GetVttbr());
                for (const View &view : g_views) {
                    if (view.state.load(std::memory_order_acquire) == Stage2Views::State_Active) {
                        replay(view.vttbr);
                    }
                }
                THERMOSPHERE_SET_SYSREG(vttbr_el2, current);
                isb();
            }
            dsb();
        }

    }

    void Stage2Views::HandleCall(ExceptionStackFrame *frame, u32 functionId)
    {
        Result result = Result_Success;
        if (functionId == HookFunctionId) {
            const u32 pid = static_cast<u32>(frame->ReadRegister(1));
            const uintptr_t va = frame->ReadRegister(2) & ~0xFFFul;
            const u64 pattern = frame->ReadRegister(3);
            u32 index = MaxViews;
            if (va == 0 || pid == 0xFFFFFFFFu) {
                result = Result_InvalidArgument;
            } else {
                std::scoped_lock lk{g_lock};
                for (u32 i = 0; i < MaxViews && result == Result_Success; i++) {
                    if (g_views[i].state.load(std::memory_order_relaxed) != State_None && g_views[i].pid == pid) {
                        index = i;
                        result = Result_Busy;
                    }
                }
                for (u32 i = 0; i < MaxViews && result == Result_Success && index == MaxViews; i++) {
                    View &view = g_views[i];
                    if (view.state.load(std::memory_order_relaxed) == State_None) {
                        index = i;
                        view.pid = pid;
                        view.va = va;
                        view.pattern = pattern;
                        view.ipa = 0;
                        view.vttbr = 0;
                        view.state.store(State_Pending, std::memory_order_release);
                        g_active.store(true, std::memory_order_release);
                    }
                }
                if (index == MaxViews) {
                    result = Result_Full;
                }
            }
            DEBUG("EL2: stage 2 views: hook of process %u's 0x%lx (pattern 0x%lx): result %lu, view %u\n", pid, va, pattern, result, index);
            frame->WriteRegister(1, index);
        } else {
            const u64 index = frame->ReadRegister(1);
            if (index >= MaxViews) {
                result = Result_InvalidArgument;
            } else {
                const View &view = g_views[index];
                frame->WriteRegister(1, view.state.load(std::memory_order_acquire));
                frame->WriteRegister(2, view.ipa);
                frame->WriteRegister(3, view.pid);
            }
        }
        frame->WriteRegister(0, result);
    }

    bool Stage2Views::HandleSystemRegisterWrite(u32 normalizedIss, u64 value)
    {
        switch (normalizedIss) {
#define THERMOSPHERE_VIEWS_WRITE_THROUGH(reg) case EncodeSysregIss(reg): THERMOSPHERE_SET_SYSREG(reg, value); return true;
            THERMOSPHERE_VIEWS_WRITE_THROUGH(sctlr_el1)
            THERMOSPHERE_VIEWS_WRITE_THROUGH(ttbr0_el1)
            THERMOSPHERE_VIEWS_WRITE_THROUGH(ttbr1_el1)
            THERMOSPHERE_VIEWS_WRITE_THROUGH(tcr_el1)
            THERMOSPHERE_VIEWS_WRITE_THROUGH(esr_el1)
            THERMOSPHERE_VIEWS_WRITE_THROUGH(far_el1)
            THERMOSPHERE_VIEWS_WRITE_THROUGH(afsr0_el1)
            THERMOSPHERE_VIEWS_WRITE_THROUGH(afsr1_el1)
            THERMOSPHERE_VIEWS_WRITE_THROUGH(mair_el1)
            THERMOSPHERE_VIEWS_WRITE_THROUGH(amair_el1)
#undef THERMOSPHERE_VIEWS_WRITE_THROUGH
            case EncodeSysregIss(contextidr_el1):
                THERMOSPHERE_SET_SYSREG(contextidr_el1, value);
                if (IsPrimaryRunning()) {
                    BootProfile::NoteProcess(static_cast<u32>(value));
                    if (g_active.load(std::memory_order_acquire)) {
                        SwitchTo(static_cast<u32>(value));
                    }
                }
                return true;
            default:
                if (IsTlbMaintenance(normalizedIss)) {
                    ReplayTlbMaintenance(normalizedIss, value);
                    return true;
                }
                return false;
        }
    }

    void Stage2Views::SyncTraps()
    {
        // Views need the stage 1 registers (process switches) and TLB maintenance; the boot profile only the former
        constexpr u64 Traps = HCR_TVM | HCR_TTLB;
        const u64 hcr = THERMOSPHERE_GET_SYSREG(hcr_el2);
        const u64 wanted = g_active.load(std::memory_order_acquire) ? Traps :
            BootProfile::IsFollowingProcesses() ? HCR_TVM : 0;
        if ((hcr & Traps) != wanted) {
            THERMOSPHERE_SET_SYSREG(hcr_el2, (hcr & ~Traps) | wanted);
            isb();
        }
    }

    u64 Stage2Views::GetVttbr(const Guest &guest)
    {
        const u64 vttbr = g_coreVttbr[currentCoreCtx->GetCoreId()];
        return guest.IsPrimary() && vttbr != 0 ? vttbr : guest.GetVttbr();
    }

    void Stage2Views::Reset()
    {
        std::scoped_lock lk{g_lock};
        if (!g_active.load(std::memory_order_relaxed)) {
            return;
        }
        for (View &view : g_views) {
            view.state.store(State_None, std::memory_order_relaxed);
        }
        for (u64 &vttbr : g_coreVttbr) {
            vttbr = 0;
        }
        g_active.store(false, std::memory_order_release);
        THERMOSPHERE_SET_SYSREG(vttbr_el2, Guest::GetPrimary().GetVttbr());
        isb();
        DEBUG("EL2: stage 2 views: all gone (the system sleeps)\n");
    }

}
