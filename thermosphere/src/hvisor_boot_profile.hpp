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

    /*
        Timeline of a coldboot, for benchmarking how long Horizon takes to come up through us: when the hypervisor was
        entered, where its own setup spent its time, when each core entered the kernel, and the first time Horizon made
        each secure monitor call (configuration items told apart), which tells how far its boot got (the kernel's own
        calls, then spl's, then FS's key derivation, ...). Ticks of the generic timer (what svcGetSystemTick returns);
        on Tegra, tied to the SoC's microsecond counter (TIMERUS), which counts from the SoC's reset, so the boot chain
        before us (bootrom, payload, fusee, exosphere) shows up as well.

        Recording stops at the dump (see hvisor_traps_smc.cpp, configuration item 65131), which writes the timeline
        into the log; from then on, NoteSmc costs one load. Kept in .tempbss: a warmboot starts nothing new and
        keeps nothing.
    */
    class BootProfile final {
        public:
            static constexpr size_t MaxEntries = 256;

            // Boot core, coldboot, first thing in Main: tick is cntpct_el0 as start.s read it on entry
            static void Start(u64 entryTick);
            // Hypervisor-side steps; the description must outlive the profile (a string literal)
            static void Mark(const char *what, u64 arg = 0);
            static void MarkKernelEntry(u32 coreId, uintptr_t entrypoint);
            // From the host, through Horizon (configuration item 65130): a point it saw (Horizon's USB device, the
            // lock screen, ...), numbered in order; returns the tick
            static u64 MarkHost();
            // Primary guest's calls, before we act on them: the first one of each (and of each configuration item)
            static void NoteSmc(u32 smcId, u32 funcId, u64 x1);
            // While this holds, the kernel's switches between processes are trapped (CONTEXTIDR_EL1, see Stage2Views),
            // for NoteProcess: the first time each process runs. Stops by itself once the boot is long over.
            static bool IsFollowingProcesses();
            static void NoteProcess(u32 pid);
            // The core is about to wait for an interrupt (wfi), on behalf of the primary guest; and back to the guest
            // (every exception return to it), which also has wfi trapped while we follow (idle time)
            static void NoteIdle();
            static void OnGuestResume();
            // Any interrupt we take (acknowledged), with the frame it interrupted: where the guest was, counted per pc
            static void SampleGuest(const ExceptionStackFrame *frame);
            // Writes the timeline into the log, stops recording; returns the number of entries
            static size_t Dump();
    };

}
