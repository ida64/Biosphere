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

#include "hvisor_vcpu.hpp"
#include "hvisor_guest.hpp"
#include "hvisor_core_context.hpp"
#include "hvisor_stage2_views.hpp"
#include "hvisor_irq_manager.hpp"

#include "cpu/hvisor_cpu_instructions.hpp"
#include "cpu/hvisor_cpu_sysreg_general.hpp"
#include "platform/hvisor_platform.hpp"

namespace ams::hvisor {

    namespace {

        constexpr u64 InitialSpsr       = (0xFul << 6) | (1ul << 2) | 1ul;  // EL1h+DAIF
        constexpr u64 InitialSctlrEl1   = 0x00C50838ul;                     // MMU and caches disabled

        constexpr bool IsTimerEnabledAndUnmasked(u64 ctl)
        {
            return (ctl & (cpu::CNTCTL_ENABLE | cpu::CNTCTL_IMASK)) == cpu::CNTCTL_ENABLE;
        }

    }

    void VCpu::Initialize(Guest *guest, u32 coreId)
    {
        m_guest = guest;
        m_coreId = coreId;
        m_state.store(State::PoweredOff);
        m_loaded = false;
        m_currentFrame = &m_frame;
    }

    void VCpu::AdoptCurrentContext(ExceptionStackFrame *frame)
    {
        m_loaded = true;
        m_currentFrame = frame;
        m_state.store(State::Runnable);
    }

    bool VCpu::PowerOn(uintptr_t entrypoint, u64 argument, u64 now, u64 virtualCounterOffset)
    {
        // Note: a powered off vCPU is never loaded (see CompletePowerOff), we're free to write to its saved state.
        if (GetState() != State::PoweredOff) {
            return false;
        }

        m_frame = {};
        m_frame.spsr_el2 = InitialSpsr;
        m_frame.elr_el2 = entrypoint;
        m_frame.x[0] = argument;
        m_frame.cntpct_el0 = now;

        m_systemRegisters = {};
        m_systemRegisters.sctlr_el1 = InitialSctlrEl1;

        m_fpuRegisters = {};
        m_gicCpuInterfaceState = VirtualGic::GetResetCpuInterfaceState();

        m_virtualCounterOffset = virtualCounterOffset;
        m_emulPtimerCval = 0;

        // Publish
        cpu::dmb();
        m_state.store(State::Runnable);
        return true;
    }

    void VCpu::RequestPowerOff()
    {
        State state = GetState();
        while (state == State::Runnable || state == State::Blocked) {
            if (m_state.compare_exchange_weak(state, State::Stopping)) {
                break;
            }
        }
    }

    void VCpu::InjectSError()
    {
        m_pendingVirtualSError = true;
        if (m_loaded) {
            THERMOSPHERE_SET_SYSREG(hcr_el2, THERMOSPHERE_GET_SYSREG(hcr_el2) | cpu::HCR_VSE);
        }
    }

    void VCpu::CompletePowerOff()
    {
        ENSURE(GetState() == State::Stopping);

        // Forget about the interrupts the vCPU had, list registers included if it is the loaded one
        m_guest->GetVirtualGic().ResetCpuInterface(m_coreId);

        if (m_loaded) {
            THERMOSPHERE_SET_SYSREG(hcr_el2, THERMOSPHERE_GET_SYSREG(hcr_el2) & ~cpu::HCR_VSE);
        }
        m_loaded = false;
        m_pendingVirtualSError = false;
        m_currentFrame = &m_frame;

        cpu::dmb();
        m_state.store(State::PoweredOff);
    }

    void VCpu::Block()
    {
        ENSURE(m_loaded);

        State expected = State::Runnable;
        m_state.compare_exchange_strong(expected, State::Blocked);
    }

    bool VCpu::Wake()
    {
        State expected = State::Blocked;
        return m_state.compare_exchange_strong(expected, State::Runnable);
    }

    u64 VCpu::GetVirtualTimerCompareValue() const
    {
        return m_loaded ? THERMOSPHERE_GET_SYSREG(cntv_cval_el0) : m_systemRegisters.cntv_cval_el0;
    }

    bool VCpu::HasWakeupCondition(u64 now) const
    {
        // Note: wfi wakes up on interrupts regardless of whether the guest has masked them.
        // Timers: we can't rely on the timer interrupts themselves, these are disabled while the vCPU isn't running.
        const u64 virtualNow = now - m_virtualCounterOffset;
        if (IsTimerEnabledAndUnmasked(m_currentFrame->cntv_ctl_el0) && GetVirtualTimerCompareValue() <= virtualNow) {
            return true;
        }
        if (IsTimerEnabledAndUnmasked(m_currentFrame->cntp_ctl_el0) && m_emulPtimerCval <= virtualNow) {
            return true;
        }

        return m_guest->GetVirtualGic().HasPendingInterrupt(m_coreId);
    }

    std::optional<u64> VCpu::GetNextTimerDeadline() const
    {
        std::optional<u64> deadline{};

        if (IsTimerEnabledAndUnmasked(m_currentFrame->cntv_ctl_el0)) {
            deadline = GetVirtualTimerCompareValue() + m_virtualCounterOffset;
        }
        if (IsTimerEnabledAndUnmasked(m_currentFrame->cntp_ctl_el0)) {
            u64 physDeadline = m_emulPtimerCval + m_virtualCounterOffset;
            deadline = deadline ? std::min(*deadline, physDeadline) : physDeadline;
        }

        return deadline;
    }

    void VCpu::SyncTimerInterruptsActiveState() const
    {
        // The timer interrupts are per-core, and shared by all the vCPUs pinned to that core.
        // We forward them by keeping the physical interrupt active until the guest is done with it:
        // that state has to follow the vCPU, otherwise one vCPU still handling its timer interrupt
        // would prevent the timers of the next one from firing.
        for (u32 irqId: { platform::GuestVirtualTimerIrqId, platform::GuestPhysicalTimerIrqId }) {
            IrqManager::SetInterruptActiveState(irqId, m_guest->GetVirtualGic().IsInterruptPendingOrActive(m_coreId, irqId));
        }
    }

    void VCpu::SaveContext(ExceptionStackFrame *frame)
    {
        ENSURE(m_loaded && frame == m_currentFrame);

        // SErrors are asynchronous: one this vCPU caused may not have been taken yet. Take it now (it
        // comes back to us, see HandleSError) rather than once another vCPU runs.
        cpu::dsbSy();
        cpu::isb();
        __asm__ __volatile__("msr daifclr, #4\n isb\n msr daifset, #4" ::: "memory");

        // A virtual SError the vCPU hasn't taken yet is still its own
        const u64 hcr = THERMOSPHERE_GET_SYSREG(hcr_el2);
        m_pendingVirtualSError = (hcr & cpu::HCR_VSE) != 0;
        THERMOSPHERE_SET_SYSREG(hcr_el2, hcr & ~cpu::HCR_VSE);

        // If the debugger has modified the FPU registers, this is when they have to reach the hardware
        FpuRegisterCache::GetInstance().CleanInvalidate();

        m_frame = *frame;

#define THERMOSPHERE_VCPU_SAVE_REGISTER(reg) m_systemRegisters.reg = THERMOSPHERE_GET_SYSREG(reg);
        THERMOSPHERE_VCPU_SYSTEM_REGISTERS(THERMOSPHERE_VCPU_SAVE_REGISTER)
#undef THERMOSPHERE_VCPU_SAVE_REGISTER

        FpuRegisterCache::DumpRegisters(&m_fpuRegisters);

        m_guest->GetVirtualGic().SaveCpuInterface(m_gicCpuInterfaceState);

        m_currentFrame = &m_frame;
        m_loaded = false;
    }

    void VCpu::LoadContext(ExceptionStackFrame *frame)
    {
        ENSURE(!m_loaded);

        *frame = m_frame;
        m_currentFrame = frame;
        m_loaded = true;

        // Stage 2 translation tables (the primary guest's: maybe a view of them, see Stage2Views). TLB entries are
        // tagged with the VMID, there's nothing to flush.
        THERMOSPHERE_SET_SYSREG(vttbr_el2, Stage2Views::GetVttbr(*m_guest));

        u64 hcr = THERMOSPHERE_GET_SYSREG(hcr_el2) & ~cpu::HCR_VSE;
        THERMOSPHERE_SET_SYSREG(hcr_el2, m_pendingVirtualSError ? hcr | cpu::HCR_VSE : hcr);

#define THERMOSPHERE_VCPU_LOAD_REGISTER(reg) THERMOSPHERE_SET_SYSREG(reg, m_systemRegisters.reg);
        THERMOSPHERE_VCPU_SYSTEM_REGISTERS(THERMOSPHERE_VCPU_LOAD_REGISTER)
#undef THERMOSPHERE_VCPU_LOAD_REGISTER
        cpu::isb();

        FpuRegisterCache::ReloadRegisters(&m_fpuRegisters);

        // Timers. This is done again right before running (see PrepareToRun), but the virtual GIC needs
        // the timer interrupt lines to be those of this vCPU when it looks at them below.
        THERMOSPHERE_SET_SYSREG(cntvoff_el2, m_virtualCounterOffset);
        THERMOSPHERE_SET_SYSREG(cntp_cval_el0, m_emulPtimerCval + m_virtualCounterOffset);
        THERMOSPHERE_SET_SYSREG(cntp_ctl_el0, frame->cntp_ctl_el0);
        THERMOSPHERE_SET_SYSREG(cntv_ctl_el0, frame->cntv_ctl_el0);
        cpu::isb();

        SyncTimerInterruptsActiveState();
        m_guest->GetVirtualGic().LoadCpuInterface(m_gicCpuInterfaceState);
    }

    void VCpu::PrepareToRun(ExceptionStackFrame *frame)
    {
        ENSURE(m_loaded && frame == m_currentFrame);

        // Update virtual counter
        THERMOSPHERE_SET_SYSREG(cntvoff_el2, m_virtualCounterOffset);

        // The emulated physical timer is backed by the real one, with a compare value in physical time
        THERMOSPHERE_SET_SYSREG(cntp_cval_el0, m_emulPtimerCval + m_virtualCounterOffset);

        // Restore timer interrupt config
        THERMOSPHERE_SET_SYSREG(cntp_ctl_el0, frame->cntp_ctl_el0);
        THERMOSPHERE_SET_SYSREG(cntv_ctl_el0, frame->cntv_ctl_el0);
    }

}
