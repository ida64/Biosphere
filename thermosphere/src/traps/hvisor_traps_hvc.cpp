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

#include "hvisor_traps_hvc.hpp"
#include "hvisor_traps_psci.hpp"
#include "../hvisor_core_context.hpp"
#include "../hvisor_exception_dispatcher.hpp"
#include "../hvisor_guest.hpp"

namespace ams::hvisor::traps {

    void HandleHvc(ExceptionStackFrame *frame, cpu::ExceptionSyndromeRegister esr)
    {
        // For the secondary guests, hvc is the other way to make PSCI calls.
        // Note: unlike a trapped smc, the return address already is past the instruction.
        if (!currentCoreCtx->GetCurrentVCpu()->GetGuest().IsPrimary()) {
            HandleSecondaryGuestServiceCall(frame);
            return;
        }

        u32 id = esr.iss;
        switch (id) {
            default:
                DEBUG("Unhandled hypercall: 0x%x.\n", id);
                DumpStackFrame(frame, false);
                break;
        }
    }

}
