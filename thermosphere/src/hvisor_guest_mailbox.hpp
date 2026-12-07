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
        Messages between the primary guest and the first secondary guest, one queue each way. What's in them
        is up to the guests: we only carry them, in order.

        Calls (SMC calling convention, "vendor-specific hypervisor service" range): smc from the primary guest
        (from userland, through svcCallSecureMonitor, the kernel translating x1, see below), hvc or smc from
        the secondary guest:
            - Send:     x0 = 0xC6000001, x1 = address of the message, x2 = its size (1 to MaxMessageSize).
                        Returns x0 = result.
            - Receive:  x0 = 0xC6000002, x1 = address of a buffer, x2 = its size.
                        Returns x0 = result, x1 = size of the message received, 0 if there was none.
        Addresses are physical ones (IPAs), of RAM of the caller's, and buffers can't cross a page boundary.
        For the primary guest, bits 8 to 15 of x0 are ignored: Horizon's kernel uses bit 9 to know it has to
        translate x1 from a virtual address of the calling process.
    */
    class GuestMailbox final {
        public:
            static constexpr size_t MaxMessageSize = 0x1000;

            static constexpr u32 SendFunctionId     = 0xC6000001;
            static constexpr u32 ReceiveFunctionId  = 0xC6000002;

            enum Result : u64 {
                Result_Success          = 0,
                Result_Full             = 1, // try again later
                Result_InvalidArgument  = 2,
                Result_NotPresent       = 3, // no secondary guest
            };

            static bool IsMailboxFunction(u32 functionId)
            {
                return functionId == SendFunctionId || functionId == ReceiveFunctionId;
            }

            // On return, the caller has to skip the instruction if needed
            static void HandleCall(ExceptionStackFrame *frame, Guest &caller, u32 functionId);
    };

}
