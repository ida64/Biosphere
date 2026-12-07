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
        Pausing the primary guest: none of its virtual CPUs runs, the secondary guests get all the cores. Its
        interrupts and timers wait for it, as they do when one of its virtual CPUs isn't scheduled; its devices
        go on without it. It resumes when the time it asked for is up, when the secondary guest says so, or when
        the user holds the buttons the platform says (both volume buttons on the Switch). Meanwhile, the panel
        shows the secondary guest's frame buffer, if it has one (see GuestDisplay).

        Calls (SMC calling convention, as for GuestMailbox):
            - Pause:    x0 = 0xC6000009, from the primary guest (userland, through svcCallSecureMonitor),
                        x1 = for how long at most, in milliseconds (1 to MaxPauseMs). Takes effect on return.
            - Resume:   x0 = 0xC600000A, from the secondary guest.
            - Status:   x0 = 0xC600000B, from either. Returns x1 = 1 if paused, then, about the last pause:
                        x2 = how long it lasted, x3 = how much CPU time the first secondary guest got during it,
                        x4 = the same for the primary guest (in counter ticks, all cores together),
                        x5 = counter frequency, x6 = why it ended (a ResumeReason), x7 = how many frames of the
                        secondary guest's we drew on the screen meanwhile.
        All return x0 = result (see GuestMailbox::Result).
    */
    class GuestPause final {
        public:
            static constexpr u32 PauseFunctionId    = 0xC6000009;
            static constexpr u32 ResumeFunctionId   = 0xC600000A;
            static constexpr u32 StatusFunctionId   = 0xC600000B;

            static constexpr u64 MaxPauseMs = 10 * 60 * 1000;

            enum ResumeReason : u64 {
                ResumeReason_None       = 0,
                ResumeReason_TimeLimit  = 1,
                ResumeReason_Buttons    = 2,
                ResumeReason_Guest      = 3,
            };

            static bool IsPauseFunction(u32 functionId)
            {
                return functionId >= PauseFunctionId && functionId <= StatusFunctionId;
            }

            static void HandleCall(ExceptionStackFrame *frame, Guest &caller, u32 functionId);

            static bool IsPrimaryPaused();

            // Which pause this is (they're numbered from 1); 0 when the primary guest isn't paused
            static u64 GetPauseNumber();

            // For GuestDisplay: it drew a frame on the screen, during this pause
            static void CountFrameOnScreen();

            // For the scheduler, on each core, every time it runs: resumes the primary guest if it's time to
            static void Update(u64 now);

            // When the scheduler of the current core has to look again (Update), while the primary guest is paused
            static std::optional<u64> GetNextCheck(u64 now);

            // For the scheduler: the current core has run a virtual CPU of that guest for that long
            static void AccountRunTime(u32 guestId, u64 ticks);

            /*
                For the hypervisor's own use of the primary guest's devices and RAM, from a trap of the primary guest's
                (the current core is then the hypervisor's until Release): stops the primary guest on every other core
                and waits until each of them has left it, its caches cleaned (AcknowledgeStop), then cleans this core's:
                what the primary guest wrote is in DRAM. Neither a time limit nor the buttons end it. Fails (false) if a
                pause is already on, or if a core doesn't leave the guest in time. excludedCores (a mask): cores not waited
                for, known to be stuck elsewhere (in the secure monitor).
            */
            static bool StopPrimaryForHypervisor(u32 excludedCores = 0);
            static void ReleasePrimaryFromHypervisor();

            // For the scheduler, on a core with nothing to run: if the hypervisor is stopping the primary guest, this
            // core has left it (caches cleaned, once per stop)
            static void AcknowledgeStop();
    };

}
