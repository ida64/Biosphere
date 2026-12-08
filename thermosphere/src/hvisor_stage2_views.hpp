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
        Per-process views of the primary guest's memory (the ARM counterpart of EPT views): a view is a set of stage 2
        translation tables of its own, with a VMID of its own, which differs from the primary guest's in one page. While
        the process the view is for runs on a core, that core's VTTBR_EL2 points to the view; anywhere else, the page is
        what it always was. The TLBs tag what they hold with the VMID: switching views flushes nothing.

        How we follow the processes: Horizon's kernel writes each process' id into CONTEXTIDR_EL1 when it switches to it
        (0xFFFFFFFF for none), which we trap (HCR_EL2.TVM, with the other stage 1 registers, written through) while any
        view exists. The kernel's TLB maintenance only reaches the VMID it runs with: we trap it as well (HCR_EL2.TTLB)
        and do it for the primary guest's VMID and every view's.

        Calls (primary guest, smc, as svcCallSecureMonitor passes them from a process):
            - Hook:   x0 = 0xC6000020, x1 = a process id, x2 = a virtual address of its, x3 = a 64-bit pattern. That
                      process' page at x2 reads, from then on, for that process only, as the pattern repeated (its
                      writes go there too). Returns x0 = result, x1 = the view's index. The view is made the first
                      time the process runs after the call (where its page is, in the primary guest's memory, is
                      known only then).
            - Status: x0 = 0xC6000021, x1 = a view's index. Returns x0 = result, x1 = its state (see State), x2 = the
                      intermediate physical address of the page (once made), x3 = the process id.
        Bits 8 to 15 of x0 are ignored (see GuestMailbox). One view per process; views go when the system sleeps.
    */
    class Stage2Views final {
        public:
            static constexpr u32 HookFunctionId   = 0xC6000020;
            static constexpr u32 StatusFunctionId = 0xC6000021;

            enum Result : u64 {
                Result_Success          = 0,
                Result_Full             = 1, // no view left
                Result_InvalidArgument  = 2,
                Result_Busy             = 3, // the process has a view already
            };

            enum State : u64 {
                State_None      = 0,
                State_Pending   = 1, // until the process runs
                State_Active    = 2,
                State_Failed    = 3, // the address isn't mapped in the process, or its page can't be remapped
            };

            static bool IsViewsFunction(u32 functionId)
            {
                return functionId == HookFunctionId || functionId == StatusFunctionId;
            }

            // On return, the caller has to skip the instruction
            static void HandleCall(ExceptionStackFrame *frame, u32 functionId);

            // Trapped stage 1 register writes and TLB maintenance (normalized ISS, see HandleMsrMrsTrap). Returns
            // whether it was one of those (written through, done for every VMID).
            static bool HandleSystemRegisterWrite(u32 normalizedIss, u64 value);

            // Before returning to a guest: this core traps what views need, exactly while there are any
            static void SyncTraps();

            // For VCpu::LoadContext: the stage 2 tables this core runs the guest with
            static u64 GetVttbr(const Guest &guest);

            // The system going to sleep (the cores but this one off): no views anymore
            static void Reset();
    };

}
