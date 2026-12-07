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

namespace ams::hvisor {

    class Guest;

    /*
        A screen and a keyboard for the first secondary guest, which the primary guest shows and drives.

        The secondary guest draws into a frame buffer of its own RAM, which it tells us about; the primary guest
        copies it from there, and sends it key events. Calls (SMC calling convention, as for GuestMailbox):

        From the secondary guest (hvc or smc):
            - DisplaySet:       x0 = 0xC6000003, x1 = address of the frame buffer, x2 = its size, x3 = width
                                (bits 0-15) and height (bits 16-31), x4 = bytes per line. 32-bit pixels, xRGB.
            - DisplayPresent:   x0 = 0xC6000006. A new frame is there. While the primary guest is paused (see
                                GuestPause), we draw it on the screen the primary guest left, ourselves.
            - InputReceive:     x0 = 0xC6000008. Returns x1 = number of events (up to 6), in x2 to x7.
        From the primary guest (smc, from userland through svcCallSecureMonitor):
            - DisplayInfo:      x0 = 0xC6000004. Returns x1 = width and height (as above), x2 = bytes per line,
                                x3 = size, x4 = number of frames presented so far. x1 = 0: no screen (yet).
            - DisplayRead:      x0 = 0xC6000005, x1 = offset in the frame buffer (multiple of the page size),
                                x2 to x7 = addresses of pages to copy the frame buffer to, from that offset on
                                (0: none). Horizon's kernel translates those from virtual addresses: bits 10 to 15
                                of x0. Returns x1 = number of pages copied.
            - InputSend:        x0 = 0xC6000007, x1 = number of events (up to 6), in x2 to x7.
        Key events are the guest's business: we carry 32-bit values, in order, dropping them when full.
        All return x0 = result (see GuestMailbox::Result).
    */
    class GuestDisplay final {
        public:
            static constexpr u32 DisplaySetFunctionId       = 0xC6000003;
            static constexpr u32 DisplayInfoFunctionId      = 0xC6000004;
            static constexpr u32 DisplayReadFunctionId      = 0xC6000005;
            static constexpr u32 DisplayPresentFunctionId   = 0xC6000006;
            static constexpr u32 InputSendFunctionId        = 0xC6000007;
            static constexpr u32 InputReceiveFunctionId     = 0xC6000008;

            static bool IsDisplayFunction(u32 functionId)
            {
                return functionId >= DisplaySetFunctionId && functionId <= InputReceiveFunctionId;
            }

            static void HandleCall(ExceptionStackFrame *frame, Guest &caller, u32 functionId);
    };

}
