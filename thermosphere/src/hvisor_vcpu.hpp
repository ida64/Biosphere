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

#pragma once

#include "defines.hpp"
#include "hvisor_exception_stack_frame.hpp"
#include "hvisor_fpu_register_cache.hpp"
#include "hvisor_virtual_gic.hpp"

// EL1&0 system registers which belong to a virtual CPU and are swapped on context switch.
// What is not there: sp_el0/sp_el1/elr_el2/spsr_el2 and the timer control registers (they live in the
// exception stack frame), the debug registers (owned by the hypervisor, guest accesses are trapped),
// and the registers only an AArch32 EL1 would use (we only support AArch64 kernels).
// mdscr_el1 is there even though the guest can't access it: it holds the single-step state of whatever
// the debugger is stepping, which has to follow the virtual CPU.
#define THERMOSPHERE_VCPU_SYSTEM_REGISTERS(X) \
    X(sctlr_el1)        X(actlr_el1)        X(cpacr_el1)        \
    X(ttbr0_el1)        X(ttbr1_el1)        X(tcr_el1)          \
    X(esr_el1)          X(far_el1)          X(afsr0_el1)        X(afsr1_el1)    \
    X(mair_el1)         X(amair_el1)        X(vbar_el1)         X(contextidr_el1)   \
    X(tpidr_el0)        X(tpidrro_el0)      X(tpidr_el1)        \
    X(par_el1)          X(cntkctl_el1)      X(csselr_el1)       \
    X(elr_el1)          X(spsr_el1)         X(mdscr_el1)        X(cntv_cval_el0)

namespace ams::hvisor {

    class Guest;

    /*
        A virtual CPU of a guest.

        vCPU number N of every guest is pinned to physical core N: it only ever runs there, and at most
        one of them is "loaded" on that core at any time (see Scheduler). While a vCPU is loaded, its
        general-purpose registers live in the exception stack frame at the top of the core's stack and
        the rest of its state in the actual hardware registers; otherwise everything is saved in here.

        Unless noted otherwise, a vCPU must only be touched from its own core.
    */
    class VCpu final {
        NON_COPYABLE(VCpu);
        NON_MOVEABLE(VCpu);
        public:
            enum class State : u32 {
                PoweredOff = 0,
                Runnable,
                Blocked,        // Waiting for an interrupt (trapped wfi)
                Stopping,       // Power off requested: must not run, its core has yet to let go of it
            };

        private:
            struct SystemRegisters {
#define THERMOSPHERE_VCPU_DECLARE_FIELD(reg) u64 reg;
                THERMOSPHERE_VCPU_SYSTEM_REGISTERS(THERMOSPHERE_VCPU_DECLARE_FIELD)
#undef THERMOSPHERE_VCPU_DECLARE_FIELD
            };

        private:
            Guest *m_guest = nullptr;
            u32 m_coreId = 0;
            std::atomic<State> m_state{State::PoweredOff};
            bool m_loaded = false;

            // Where the general-purpose registers currently are: m_frame, or the frame on the stack if loaded
            ExceptionStackFrame *m_currentFrame = nullptr;

            // Timers. The guest's view of time ("virtual counter") is the physical counter minus a fixed offset,
            // the same for all the vCPUs of a guest: 0 for the primary guest, what the counter was when they
            // started for the secondary ones. Guests rely on the counter being the same on all their CPUs.
            // The emulated physical timer compare value is in that time base.
            u64 m_virtualCounterOffset = 0;
            u64 m_emulPtimerCval = 0;

            // A virtual SError is pending (see HandleSError); taken by the vCPU once it unmasks them
            bool m_pendingVirtualSError = false;

            // Saved state, valid when not loaded
            ExceptionStackFrame m_frame{};
            SystemRegisters m_systemRegisters{};
            FpuRegisterCache::Storage m_fpuRegisters{};
            VirtualGic::CpuInterfaceState m_gicCpuInterfaceState{};

        private:
            u64 GetVirtualTimerCompareValue() const;
            void SyncTimerInterruptsActiveState() const;

        public:
            constexpr VCpu() = default;

            void Initialize(Guest *guest, u32 coreId);

            Guest &GetGuest() const                                 { return *m_guest; }
            u32 GetCoreId() const                                   { return m_coreId; }

            // Can be called from any core
            State GetState() const                                  { return m_state.load(); }
            bool IsRunnable() const                                 { return GetState() == State::Runnable; }

            bool IsLoaded() const                                   { return m_loaded; }

            u64 GetVirtualCounterOffset() const                     { return m_virtualCounterOffset; }

            u64 GetEmulPtimerCval() const                           { return m_emulPtimerCval; }
            void SetEmulPtimerCval(u64 cval)                        { m_emulPtimerCval = cval; }

            // Makes the vCPU the one loaded on the current core, using the registers and hardware state
            // as they currently are. This is how the first vCPU to run on a core comes to be.
            void AdoptCurrentContext(ExceptionStackFrame *frame);

            // Powers the vCPU on, to start executing at the given address with the given argument, with
            // everything else in its architectural reset state. Can be called from any core, but not
            // concurrently for the same vCPU (see Guest::PowerOnVCpu).
            // Returns false if the vCPU wasn't (completely) powered off.
            bool PowerOn(uintptr_t entrypoint, u64 argument, u64 now, u64 virtualCounterOffset);

            // Can be called from any core. The vCPU's core has to reschedule for this to take effect.
            void RequestPowerOff();

            // Second half of the above, on the vCPU's own core: discards the vCPU's context.
            void CompletePowerOff();

            // Blocking, for trapped wfi; only for the loaded vCPU.
            void Block();

            // Can be called from any core. Returns whether the vCPU was blocked.
            bool Wake();

            // Whether a blocked vCPU has a reason to run again
            bool HasWakeupCondition(u64 now) const;

            // Only for the vCPU loaded on the current core
            void InjectSError();

            // The earliest physical counter value at which one of the vCPU's timers will fire, if any.
            // Only meaningful while the vCPU isn't running.
            std::optional<u64> GetNextTimerDeadline() const;

            // Context switch. frame is the frame on the stack of the current core.
            void SaveContext(ExceptionStackFrame *frame);
            void LoadContext(ExceptionStackFrame *frame);

            // To be called right before running the (loaded) vCPU: programs the counter offset and the timers.
            void PrepareToRun(ExceptionStackFrame *frame);
    };

}
