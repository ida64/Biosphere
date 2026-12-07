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

#include "../hvisor_exception_stack_frame.hpp"

namespace ams::hvisor::traps {

    /*
        Secure monitor / hypervisor call made by a secondary guest.

        Such a guest never gets to talk to the real secure monitor. What it gets is PSCI, implemented
        here on its virtual CPUs; anything else returns "not supported".
        The function identifier and arguments are in x0-x3 of the frame, the result is written to x0.
    */
    void HandleSecondaryGuestServiceCall(ExceptionStackFrame *frame);

}
