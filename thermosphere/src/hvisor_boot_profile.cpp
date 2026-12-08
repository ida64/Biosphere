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

#include <mutex>

#include "hvisor_boot_profile.hpp"
#include "hvisor_debug_log.hpp"
#include "hvisor_synchronization.hpp"
#include "hvisor_core_context.hpp"
#include "hvisor_guest.hpp"
#include "cpu/hvisor_cpu_instructions.hpp"
#include "cpu/hvisor_cpu_sysreg_general.hpp"
#include "platform/hvisor_platform.hpp"
#include "hvisor_boot_info.hpp"

namespace ams::hvisor {

    namespace {

        enum class Kind : u8 {
            Step,           // text, arg
            KernelEntry,    // core a, entrypoint b
            Smc,            // smc #a, function b, configuration item c (GetConfig/SetConfig only)
            Host,           // host mark number a
            Process,        // process a ran for the first time
            Loader,         // the loader's (fusee's) step a, at tick
        };

        struct Entry {
            u64 tick;
            const char *text;
            u64 b;
            u64 c;
            u32 a;
            Kind kind;
        };

        constexpr u32 GetConfigFunctionId   = 0xC3000002;  // smc #0 (users); masked as in HandleSmc
        constexpr u32 SetConfigFunctionId   = 0xC3000001;  // smc #0
        constexpr u32 KernelGetConfigFunctionId = 0xC3000004;  // smc #1

        // .tempbss: zeroed on every boot, before Start
        TEMPORARY Entry g_entries[BootProfile::MaxEntries];
        TEMPORARY size_t g_count;
        TEMPORARY u64 g_lostCount;
        TEMPORARY u64 g_hostMarks;
        TEMPORARY std::atomic<bool> g_recording;
        TEMPORARY u64 g_entryTick;
        TEMPORARY u64 g_anchorTick;
        TEMPORARY u64 g_anchorMicroseconds;
        TEMPORARY u64 g_windowTicks;
        // Processes seen running so far, by id
        constexpr u32 MaxProcessId = 1024;
        TEMPORARY std::atomic<u64> g_seenProcesses[MaxProcessId / 64];
        // Guest code samples (see SampleGuest): pid, EL1 or not, pc
        struct PcBucket {
            u64 key;
            u32 count;
        };
        constexpr u32 PcBuckets = 2048, PcReported = 96;
        TEMPORARY PcBucket g_pcBuckets[PcBuckets];
        TEMPORARY u64 g_pcSamples;
        constinit Spinlock g_pcLock{};
        constinit Spinlock g_lock{};

        u64 Now()
        {
            cpu::isb();
            return THERMOSPHERE_GET_SYSREG(cntpct_el0);
        }

        // With the lock held
        void Append(const Entry &entry)
        {
            if (g_count < BootProfile::MaxEntries) {
                g_entries[g_count++] = entry;
            } else {
                g_lostCount++;
            }
        }

        // Entries are taken for RecordingWindowSeconds after our entry (then only the dump is left to do): a boot nobody
        // benchmarks pays for none of it afterwards, process switches included
        constexpr u64 RecordingWindowSeconds = 90;

        bool Accepting(u64 now)
        {
            return g_recording.load(std::memory_order_relaxed) && now - g_entryTick < g_windowTicks;
        }

        void Record(const Entry &entry)
        {
            if (!Accepting(Now())) {
                return;
            }
            std::scoped_lock lk{g_lock};
            Append(entry);
        }

        /*
            Where the cores' time goes: per time slice of the boot (CpuSliceMilliseconds each), how long each process
            ran, by the kernel's switches between processes (CONTEXTIDR_EL1), and how long the cores waited for an
            interrupt (wfi, trapped). Processes by id up to OtherSlot; the kernel's own threads count with the process
            they interrupted.
        */
        // The first CpuWindowSeconds of the boot (the image and .tempbss share 448KB of address space, see linker.ld)
        constexpr u64 CpuSliceMilliseconds = 250;
        constexpr u64 CpuWindowSeconds = 30;
        constexpr size_t CpuSlices = CpuWindowSeconds * 1000 / CpuSliceMilliseconds;
        constexpr u32 OtherSlot = 158, IdleSlot = 159, Slots = 160;
        TEMPORARY std::atomic<u32> g_cpuTicks[CpuSlices][Slots];
        TEMPORARY u64 g_coreSince[MAX_CORE];
        TEMPORARY u32 g_coreSlot[MAX_CORE];
        TEMPORARY u32 g_coreSlotBeforeIdle[MAX_CORE];

        constexpr u32 SlotOf(u32 pid)
        {
            return pid < OtherSlot ? pid : OtherSlot;
        }

        // This core's time since the last call, to what it ran (with the profile accepting: within the window)
        void AccountCoreTime(u32 core, u64 now)
        {
            u64 since = g_coreSince[core];
            g_coreSince[core] = now;
            if (since == 0) {
                return;
            }
            const u64 sliceTicks = CpuSliceMilliseconds * THERMOSPHERE_GET_SYSREG(cntfrq_el0) / 1000;
            const u32 slot = g_coreSlot[core];
            while (since < now) {
                const u64 slice = (since - g_entryTick) / sliceTicks;
                if (slice >= CpuSlices) {
                    return;
                }
                const u64 sliceEnd = g_entryTick + (slice + 1) * sliceTicks;
                const u64 end = std::min(now, sliceEnd);
                g_cpuTicks[slice][slot].fetch_add(static_cast<u32>(end - since), std::memory_order_relaxed);
                since = end;
            }
        }

    }

    void BootProfile::Start(u64 entryTick)
    {
        g_entryTick = entryTick;
        g_windowTicks = RecordingWindowSeconds * THERMOSPHERE_GET_SYSREG(cntfrq_el0);
        g_recording.store(true);

#if defined(PLATFORM_TEGRA)
        // Same crystal as the generic timer (see platform::LogTimerCheck): one pair of readings ties them together
        g_anchorTick = Now();
        g_anchorMicroseconds = platform::ReadMicrosecondCounter();

        // The loader's steps, in that same time: before us, by the microsecond counter. Named by the host (fusee's
        // BootStep, fusee_boot_profile.hpp): our image has no room to spare.
        const u64 frequency = THERMOSPHERE_GET_SYSREG(cntfrq_el0);
        for (u32 i = 0; i < BootInfo::MaxLoaderMarks; i++) {
            const u32 us = bootInfo.loaderMarks[i];
            if (us != 0) {
                const u64 tick = g_anchorTick - (static_cast<u64>(g_anchorMicroseconds - us) * frequency / 1'000'000ul);
                Record({ .tick = tick, .text = nullptr, .b = 0, .c = 0, .a = i, .kind = Kind::Loader });
            }
        }
#endif

        Record({ .tick = entryTick, .text = "hypervisor entered", .b = 0, .c = 0, .a = 0, .kind = Kind::Step });
    }

    void BootProfile::Mark(const char *what, u64 arg)
    {
        Record({ .tick = Now(), .text = what, .b = arg, .c = 0, .a = 0, .kind = Kind::Step });
    }

    void BootProfile::MarkKernelEntry(u32 coreId, uintptr_t entrypoint)
    {
        Record({ .tick = Now(), .text = nullptr, .b = entrypoint, .c = 0, .a = coreId, .kind = Kind::KernelEntry });
    }

    bool BootProfile::IsFollowingProcesses()
    {
        return Accepting(Now());
    }

    void BootProfile::NoteProcess(u32 pid)
    {
        const u64 tick = Now();
        if (!Accepting(tick)) {
            return;
        }

        // This core ran its previous process until now
        const u32 core = currentCoreCtx->GetCoreId();
        AccountCoreTime(core, tick);
        g_coreSlot[core] = SlotOf(pid);

        // Lock-free for the processes already seen
        if (pid >= MaxProcessId || (g_seenProcesses[pid / 64].load(std::memory_order_relaxed) & (1ul << (pid % 64))) != 0) {
            return;
        }
        if ((g_seenProcesses[pid / 64].fetch_or(1ul << (pid % 64)) & (1ul << (pid % 64))) != 0) {
            return;
        }
        std::scoped_lock lk{g_lock};
        Append({ .tick = tick, .text = nullptr, .b = 0, .c = 0, .a = pid, .kind = Kind::Process });
    }

    void BootProfile::NoteIdle()
    {
        const u64 tick = Now();
        if (!Accepting(tick)) {
            return;
        }
        const u32 core = currentCoreCtx->GetCoreId();
        AccountCoreTime(core, tick);
        if (g_coreSlot[core] != IdleSlot) {
            g_coreSlotBeforeIdle[core] = g_coreSlot[core];
            g_coreSlot[core] = IdleSlot;
        }
    }

    void BootProfile::OnGuestResume()
    {
        const u64 tick = Now();
        const bool following = Accepting(tick);
        const u32 core = currentCoreCtx->GetCoreId();
        if (following && g_coreSlot[core] == IdleSlot) {
            AccountCoreTime(core, tick);
            g_coreSlot[core] = g_coreSlotBeforeIdle[core];
        }

        // Idle time is when the guest waits for an interrupt: trap wfi while following (it is already trapped with
        // several guests, see EnableGeneralTraps)
        if (Guest::GetCount() == 1) {
            const u64 hcr = THERMOSPHERE_GET_SYSREG(hcr_el2);
            if (((hcr & cpu::HCR_TWI) != 0) != following) {
                THERMOSPHERE_SET_SYSREG(hcr_el2, following ? hcr | cpu::HCR_TWI : hcr & ~cpu::HCR_TWI);
                cpu::isb();
            }
        }
    }

    void BootProfile::NoteSmc(u32 smcId, u32 funcId, u64 x1)
    {
        if (AMS_LIKELY(!g_recording.load(std::memory_order_relaxed))) {
            return;
        }

        const u64 tick = Now();
        if (!Accepting(tick)) {
            return;
        }
        const bool hasItem = (smcId == 0 && (funcId == GetConfigFunctionId || funcId == SetConfigFunctionId)) ||
            (smcId == 1 && funcId == KernelGetConfigFunctionId);
        const u64 item = hasItem ? x1 : 0;
        // Our own items (65100 on, log chunks): the host asking us, not Horizon booting
        if (hasItem && ((item >= 65100 && item < 65200) || item >= 0x40000000)) {
            return;
        }

        std::scoped_lock lk{g_lock};
        for (size_t i = 0; i < g_count; i++) {
            const Entry &e = g_entries[i];
            if (e.kind == Kind::Smc && e.a == smcId && e.b == funcId && e.c == item) {
                return;
            }
        }
        Append({ .tick = tick, .text = nullptr, .b = funcId, .c = item, .a = smcId, .kind = Kind::Smc });
    }

    u64 BootProfile::MarkHost()
    {
        const u64 tick = Now();
        if (Accepting(tick)) {
            std::scoped_lock lk{g_lock};
            Append({ .tick = tick, .text = nullptr, .b = 0, .c = 0, .a = static_cast<u32>(g_hostMarks++), .kind = Kind::Host });
        }
        return tick;
    }

    size_t BootProfile::Dump()
    {
        std::scoped_lock lk{g_lock};
        if (!g_recording.exchange(false)) {
            DEBUG("EL2: bp none\n");
            return 0;
        }

        // Raw, for the host to make sense of (our image has no room to spare): a header (entry tick, counter frequency,
        // anchor tick and TIMERUS value, 0 0 without, entries lost), then per entry "tick kind a b c text" ("-": none)
        const u64 frequency = THERMOSPHERE_GET_SYSREG(cntfrq_el0);
        DEBUG("EL2: bp start %lu %lu %lu %lu %lu\n", g_entryTick, frequency, g_anchorTick, g_anchorMicroseconds, g_lostCount);
        for (size_t i = 0; i < g_count; i++) {
            const Entry &e = g_entries[i];
            DEBUG("EL2: bp %lu %u %u %lx %lx %s\n", e.tick, static_cast<u32>(e.kind), e.a, e.b, e.c, e.text != nullptr ? e.text : "-");
        }
        DEBUG("EL2: bp end\n");

        // Where the cores' time went, per slice up to now: "slice slot:ticks" for the 8 biggest consumers
        const u64 sliceTicks = CpuSliceMilliseconds * frequency / 1000;
        const size_t slices = std::min<u64>(CpuSlices, (Now() - g_entryTick) / sliceTicks + 1);
        for (size_t s = 0; s < slices; s++) {
            char line[256];
            int length = sprintf(line, "EL2: bc %lu", s);
            bool taken[Slots] = {};
            for (int n = 0; n < 8; n++) {
                u32 best = Slots, bestTicks = 0;
                for (u32 slot = 0; slot < Slots; slot++) {
                    const u32 ticks = g_cpuTicks[s][slot].load(std::memory_order_relaxed);
                    if (!taken[slot] && ticks > bestTicks) {
                        best = slot;
                        bestTicks = ticks;
                    }
                }
                if (best == Slots) {
                    break;
                }
                taken[best] = true;
                length += sprintf(line + length, " %u:%u", best, bestTicks);
            }
            DEBUG("%s\n", line);
        }

        // The guest's hottest code, by the interrupts that came while it ran: "pid kernel pc count", the busiest first
        DEBUG("EL2: bs total %lu\n", g_pcSamples);
        for (u32 n = 0; n < PcReported; n++) {
            PcBucket *best = nullptr;
            for (PcBucket &bucket : g_pcBuckets) {
                if (bucket.count != 0 && (best == nullptr || bucket.count > best->count)) {
                    best = &bucket;
                }
            }
            if (best == nullptr) {
                break;
            }
            DEBUG("EL2: bs %lu %lu %lx %u\n", best->key >> 48, (best->key >> 47) & 1, best->key & 0x7FFFFFFFFFFFul, best->count);
            best->count = 0;
        }
        return g_count;
    }

    void BootProfile::SampleGuest(const ExceptionStackFrame *frame)
    {
        // Only what the guest was running (EL0, EL1), and only while the profile is taken
        const u64 mode = frame->spsr_el2 & 0xF;
        if (mode >= 8 || !Accepting(Now())) {
            return;
        }
        const u64 pid = THERMOSPHERE_GET_SYSREG(contextidr_el1) & 0xFFFF;
        const u64 key = (pid << 48) | (mode != 0 ? 1ul << 47 : 0) | (frame->elr_el2 & 0x7FFFFFFFFFFFul);

        std::scoped_lock lk{g_pcLock};
        g_pcSamples++;
        for (u32 i = 0, slot = static_cast<u32>((key ^ (key >> 17) ^ (key >> 31)) % PcBuckets); i < PcBuckets; i++, slot = (slot + 1) % PcBuckets) {
            PcBucket &bucket = g_pcBuckets[slot];
            if (bucket.count == 0 || bucket.key == key) {
                bucket.key = key;
                bucket.count++;
                return;
            }
        }
    }

}
