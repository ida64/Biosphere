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

    class VCpu;

    /*
        Decides which virtual CPU runs on each core.

        Virtual CPUs don't migrate: virtual CPU N of every guest only runs on physical core N. Each core
        therefore shares its time between at most one virtual CPU per guest, round-robin, with:
            - a time slice, which only matters when more than one of them wants to run;
            - immediate preemption in favour of a virtual CPU which just got something to do (it was
              waiting for an interrupt, was just powered on, or has a new physical interrupt to handle).

        The hypervisor itself isn't preemptible: all scheduling decisions are taken in one place, on the way
        back to the guest (Reschedule). The other cores can only ask for that to happen sooner.
    */
    class Scheduler final {
        private:
            struct PerCoreData {
                // When the current virtual CPU has to let another one run, if there is one
                u64 timeSliceEnd;
                std::atomic<bool> rescheduleRequested;
                // Since when the current virtual CPU runs, if it does (for GuestPause's accounting)
                u64 runningSince;
                bool running;
            };

            static std::array<PerCoreData, MAX_CORE> perCoreData;
            static u64 timeSliceTicks;

        private:
            static VCpu *PickNext(VCpu *current);
            // Runnable, and not of a paused guest (see GuestPause)
            static bool CanRun(const VCpu &vcpu);

        public:
            // To be called on every core as it boots, before anything else of the guests is used there:
            // the primary guest's virtual CPU of this core becomes the one being run, using the given
            // frame (the one at the top of the stack).
            static void InitializeForCurrentCore(ExceptionStackFrame *frame);

            // To be called with interrupts masked, right before going back to the guest. When it returns,
            // the frame and the hardware are those of the virtual CPU to run, which may not be the one
            // which was running. If none can run, this waits (servicing interrupts) until one can, or
            // until the debugger pauses the core (the caller has to check for that).
            static void Reschedule(ExceptionStackFrame *frame);

            // Can be called from any core, for any core.
            static void RequestReschedule(u32 coreId);

        public:
            constexpr Scheduler() = delete;
    };

}
