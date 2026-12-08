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

#include "hvisor_traps_wfx.hpp"

#include "../hvisor_core_context.hpp"
#include "../hvisor_generic_timer.hpp"
#include "../hvisor_vcpu.hpp"
#include "../hvisor_guest.hpp"
#include "../hvisor_boot_profile.hpp"

namespace ams::hvisor::traps {

    void WaitForInterrupt()
    {
        if (currentCoreCtx->GetCurrentVCpu()->GetGuest().IsPrimary()) {
            BootProfile::NoteIdle();
        }

        VCpu *vcpu = currentCoreCtx->GetCurrentVCpu();
        const u64 now = GenericTimer::GetSystemTick();

        // Nothing to wait for if there already is something. Otherwise, the scheduler takes it from there,
        // on our way back to the guest: see Scheduler::Reschedule.
        if (!vcpu->HasWakeupCondition(now)) {
            vcpu->Block();
        }
    }

    void HandleWfx(ExceptionStackFrame *frame, cpu::ExceptionSyndromeRegister esr)
    {
        // In any case, the instruction is done
        frame->SkipInstruction(esr.GetInstructionLength());

        // ISS bit 0: 0 for wfi, 1 for wfe. Returning right away is a valid implementation of wfe.
        if ((esr.iss & 1) == 0) {
            WaitForInterrupt();
        }
    }

}
