/*
 * Copyright (c) 2019-2020 Atmosphère-NX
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

#include "hvisor_exception_dispatcher.hpp"
#include "hvisor_core_context.hpp"
#include "hvisor_debug_manager.hpp"
#include "hvisor_irq_manager.hpp"
#include "hvisor_fpu_register_cache.hpp"
#include "hvisor_guest.hpp"
#include "hvisor_guest_timers.hpp"
#include "hvisor_memory_map.hpp"
#include "hvisor_scheduler.hpp"
#include "hvisor_stage2_views.hpp"
#include "hvisor_boot_profile.hpp"

#include "traps/hvisor_traps_data_abort.hpp"
#include "traps/hvisor_traps_hvc.hpp"
#include "traps/hvisor_traps_single_step.hpp"
#include "traps/hvisor_traps_smc.hpp"
#include "traps/hvisor_traps_sysreg.hpp"
#include "traps/hvisor_traps_wfx.hpp"

#if THERMOSPHERE_SCREEN_LOG
#include "platform/tegra/hvisor_platform_tegra_screen_log.hpp"
#endif

namespace ams::hvisor {

    void EnableGeneralTraps(void)
    {
        u64 hcr = THERMOSPHERE_GET_SYSREG(hcr_el2);

        // Trap SMC instructions
        hcr |= cpu::HCR_TSC;

        // Trap set/way isns
        hcr |= cpu::HCR_TSW;

        // Reroute physical IRQs to EL2
        hcr |= cpu::HCR_IMO;

        // Reroute SErrors to EL2: they have to reach the guest which caused them, which isn't necessarily
        // the one running when they show up (see VCpu::SaveContext)
        hcr |= cpu::HCR_AMO;

        // Make sure HVC is enabled
        hcr &= ~cpu::HCR_HCD;

        // With several guests, a virtual CPU waiting for an interrupt has to let the others run.
        // With only one, wfi might as well put the physical core to sleep directly.
        if (Guest::GetCount() > 1) {
            hcr |= cpu::HCR_TWI;
        }

        THERMOSPHERE_SET_SYSREG(hcr_el2, hcr);

        // Trap Debug Exceptions, and accesses to debug registers (the latter is implied by TDE).
        u64 mdcr = THERMOSPHERE_GET_SYSREG(mdcr_el2);
        mdcr |= cpu::MDCR_EL2_TDE | cpu::MDCR_EL2_TDRA | cpu::MDCR_EL2_TDOSA | cpu::MDCR_EL2_TDA;
        THERMOSPHERE_SET_SYSREG(mdcr_el2, mdcr);

        // Enable breakpoints and watchpoints
        THERMOSPHERE_SET_SYSREG(mdscr_el1, THERMOSPHERE_GET_SYSREG(mdscr_el1) | cpu::MDSCR_MDE);

        EnableGuestTimerTraps();
    }

    void DumpStackFrame(const ExceptionStackFrame *frame, bool sameEl)
    {
#ifndef NDEBUG
        uintptr_t stackTop = MemoryMap::GetStackTopVa(currentCoreCtx->GetCoreId());

        for (u32 i = 0; i < 30; i += 2) {
            DEBUG("x%u\t\t%016lx\t\tx%u\t\t%016lx\n", i, frame->x[i], i + 1, frame->x[i + 1]);
        }

        DEBUG("x30\t\t%016lx\n\n", frame->x[30]);
        DEBUG("elr_el2\t\t%016lx\n", frame->elr_el2);
        DEBUG("spsr_el2\t%016lx\n", frame->spsr_el2);
        DEBUG("far_el2\t\t%016lx\n", frame->far_el2);
        if (sameEl) {
            DEBUG("sp_el2\t\t%016lx\n", frame->sp_el2);
        } else {
            DEBUG("sp_el1\t\t%016lx\n", frame->sp_el1);
        }
        DEBUG("sp_el0\t\t%016lx\n", frame->sp_el0);
        DEBUG("cntpct_el0\t%016lx\n", frame->cntpct_el0);
        if (frame == currentCoreCtx->GetGuestFrame()) {
            DEBUG("cntp_ctl_el0\t%016lx\n", frame->cntp_ctl_el0);
            DEBUG("cntv_ctl_el0\t%016lx\n", frame->cntv_ctl_el0);
        } else if ((frame->sp_el2 & ~0xFFFul) + 0x1000 == stackTop) {
            // Try to dump the stack (comment if this crashes)
            const u64 *sp = reinterpret_cast<const u64 *>(frame->sp_el2);
            const u64 *spEnd = sp + 0x20;
            const u64 *spMax = reinterpret_cast<const u64 *>((frame->sp_el2 + 0xFFF) & ~0xFFFul);
            DEBUG("Stack trace:\n");
            while (sp < spEnd && sp < spMax) {
                DEBUG("\t%016lx\n", *sp++);
            }
        } else {
            DEBUG("Stack overflow/double fault detected!\n");
        }
#else
        static_cast<void>(frame);
        static_cast<void>(sameEl);
#endif
    }

#if THERMOSPHERE_SCREEN_LOG
    namespace {

        // Shows, for each core: how many times the guest was interrupted, where it last was, in which mode
        void UpdateScreenStatus(const ExceptionStackFrame *frame)
        {
            static u32 numGuestExits[MAX_CORE];

            u32 coreId = currentCoreCtx->GetCoreId();
            u32 num = ++numGuestExits[coreId];
            if (num <= 64 || (num & 0xFF) == 0) {
                // Has to fit in a quarter of the line: core, number of exits, low bits of pc, mode
                char buf[32];
                sprintf(buf, "%u %05x %08x %x", coreId, num & 0xFFFFF, static_cast<u32>(frame->elr_el2), static_cast<u32>(frame->spsr_el2 & 0xF));
                platform::ScreenLogSetStatus(coreId, buf);
            }
        }

    }
#endif

    void ExceptionEntryPostprocess(ExceptionStackFrame *frame, bool isLowerEl)
    {
#if THERMOSPHERE_SCREEN_LOG
        if (isLowerEl) {
            UpdateScreenStatus(frame);
        }
#endif
        if (isLowerEl) {
            currentCoreCtx->SetGuestFrame(frame);
            frame->cntp_ctl_el0 = THERMOSPHERE_GET_SYSREG(cntp_ctl_el0);
            frame->cntv_ctl_el0 = THERMOSPHERE_GET_SYSREG(cntv_ctl_el0);
        }
    }

    void ExceptionReturnPreprocess(ExceptionStackFrame *frame)
    {
        if (frame == currentCoreCtx->GetGuestFrame()) {
            do {
                if (currentCoreCtx->WasPaused()) {
                    // Were we paused & are we about to return to the guest?
                    IrqManager::EnterInterruptibleHypervisorCode();
                    while (!DebugManager::GetInstance().HandlePause());
                    FpuRegisterCache::GetInstance().CleanInvalidate();
                }

                // Choose what runs next on this core. This may have to wait, with interrupts unmasked,
                // until there is something to run: the debugger may pause us in the meantime.
                Scheduler::Reschedule(frame);
            } while (currentCoreCtx->WasPaused());

            // What per-process views of the guest's memory need trapped (see Stage2Views)
            Stage2Views::SyncTraps();
            // The boot profile's idle time, and wfi trapped for it while it follows the processes
            BootProfile::OnGuestResume();

            // Virtual counter, timers
            currentCoreCtx->GetCurrentVCpu()->PrepareToRun(frame);
        }
    }

    void HandleLowerElSyncException(ExceptionStackFrame *frame)
    {
        auto esr = frame->esr_el2;
        switch (esr.ec) {
            case cpu::ExceptionSyndromeRegister::CP15RTTrap:
                traps::HandleMcrMrcCP15Trap(frame, esr);
                break;
            case cpu::ExceptionSyndromeRegister::CP15RRTTrap:
                traps::HandleMcrrMrrcCP15Trap(frame, esr);
                break;
            case cpu::ExceptionSyndromeRegister::CP14RTTrap:
            case cpu::ExceptionSyndromeRegister::CP14DTTrap:
            case cpu::ExceptionSyndromeRegister::CP14RRTTrap:
                // A32 stub: Skip instruction, read 0 if necessary (there are debug regs at EL0)
                traps::HandleA32CP14Trap(frame, esr);
                break;
            case cpu::ExceptionSyndromeRegister::WFxTrap:
                traps::HandleWfx(frame, esr);
                break;
            case cpu::ExceptionSyndromeRegister::HypervisorCallA64:
                traps::HandleHvc(frame, esr);
                break;
            case cpu::ExceptionSyndromeRegister::MonitorCallA64:
                traps::HandleSmc(frame, esr);
                break;
            case cpu::ExceptionSyndromeRegister::SystemRegisterTrap:
                traps::HandleMsrMrsTrap(frame, esr);
                break;
            case cpu::ExceptionSyndromeRegister::DataAbortLowerEl:
                // Basically, stage2 translation faults
                traps::HandleLowerElDataAbort(frame, esr);
                break;
            case cpu::ExceptionSyndromeRegister::SoftwareStepLowerEl:
                traps::HandleSingleStep(frame, esr);
                break;
            case cpu::ExceptionSyndromeRegister::BreakpointLowerEl:
            case cpu::ExceptionSyndromeRegister::WatchpointLowerEl:
            case cpu::ExceptionSyndromeRegister::SoftwareBreakpointA64:
            case cpu::ExceptionSyndromeRegister::SoftwareBreakpointA32:
                DebugManager::GetInstance().ReportEvent(DebugEventInfo::Exception);
                break;
            default:
                DEBUG(
                    "Lower EL sync exception on core %u, EC = 0x%02x IL=%u ISS=0x%06x\n",
                    currentCoreCtx->GetCoreId(), static_cast<u32>(esr.ec), static_cast<u32>(esr.il), static_cast<u32>(esr.iss)
                );
                DumpStackFrame(frame, false);
                break;
        }
    }

    void HandleSameElSyncException(ExceptionStackFrame *frame)
    {
        auto esr = frame->esr_el2;
#if THERMOSPHERE_SCREEN_LOG
        // In case printing doesn't work
        platform::ScreenLogShowValue(12, "CRASH: same EL sync", 0);
        platform::ScreenLogShowValue(13, "ESR", (static_cast<u64>(esr.ec) << 26) | (static_cast<u64>(esr.il) << 25) | esr.iss);
        platform::ScreenLogShowValue(14, "ELR", frame->elr_el2);
        platform::ScreenLogShowValue(15, "FAR", frame->far_el2);
        platform::ScreenLogShowValue(16, "SP ", frame->sp_el2);
#endif
        DEBUG(
            "Same EL sync exception on core %u, EC = 0x%02x IL=%u ISS=0x%06x\n",
            currentCoreCtx->GetCoreId(), static_cast<u32>(esr.ec), static_cast<u32>(esr.il), static_cast<u32>(esr.iss)
        );
        DumpStackFrame(frame, true);
    }

    void HandleUnknownException(u32 offset)
    {
#if THERMOSPHERE_SCREEN_LOG
        platform::ScreenLogShowValue(12, "CRASH: unknown exception, offset", offset);
        platform::ScreenLogShowValue(13, "ESR", THERMOSPHERE_GET_SYSREG(esr_el2));
        platform::ScreenLogShowValue(14, "ELR", THERMOSPHERE_GET_SYSREG(elr_el2));
        platform::ScreenLogShowValue(15, "FAR", THERMOSPHERE_GET_SYSREG(far_el2));
#endif
        DEBUG("Unknown exception on core %u! (offset 0x%03x)\n", currentCoreCtx->GetCoreId(), offset);
    }

    void HandleSError(ExceptionStackFrame *frame, bool isLowerEl)
    {
        VCpu *vcpu = currentCoreCtx->GetCurrentVCpu();
        const u32 esr = static_cast<u32>(THERMOSPHERE_GET_SYSREG(esr_el2));
        DEBUG(
            "EL2: SError on core %u from %s, guest %u gets it (ESR 0x%08x, ELR 0x%lx)\n",
            currentCoreCtx->GetCoreId(), isLowerEl ? "the guest" : "a context switch",
            vcpu != nullptr ? vcpu->GetGuest().GetId() : 0, esr, frame->elr_el2
        );
        if (vcpu != nullptr) {
            vcpu->InjectSError();
        }
    }

}
