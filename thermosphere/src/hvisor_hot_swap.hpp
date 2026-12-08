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
#include "hvisor_hot_swap_image.hpp"

namespace ams::hvisor {

    /*
        Hot swap between two Horizon instances (see hvisor_hot_swap_image.hpp for what it is about).
    */
    class HotSwap final {
        public:
            // Boot core, coldboot, before any guest runs: moves the other instance's image the boot chain left in
            // DRAM (BootInfo::alternateImageAddress, which is the primary guest's RAM, soon used) into the memory
            // set aside for it, and checks it. Nothing to do without hot swap.
            static void LoadAlternateImage();

            // Whether we have a good image of the other instance (kept across deep sleep)
            static bool IsAlternateImageAvailable();

            // Its header (only if available)
            static const HotSwapImageHeader &GetAlternateImageHeader();

            // Which instance runs: false for the one the boot chain started (the secure monitor's configuration
            // is that one's)
            static bool IsAlternateInstanceRunning();

            /*
                The switch, through a deep sleep. ArmSwap: from the primary guest (a configuration item, see
                hvisor_traps_smc.cpp); returns whether it will happen (an image is available, and the other instance
                either has its RAM saved or is the other one, which can start from scratch).
                OnSystemSuspend: the last core, from the primary guest's CPU_SUSPEND at power level 2 (deep sleep),
                before it goes on: notes where the instance resumes; if armed (and FS left the card to us, see
                FsSleep), its RAM goes to its swap file and the other's comes back (see platform::SdCard::SwapRam).
                OnWake: boot core, on wake, before the primary guest resumes: if the switch happened, the other
                instance's entrypoint and argument (x0), at EL1: where its own deep sleep resumes (the secure monitor
                calls it kept for it redone first), or, the first time, its kernel put in place as the secure monitor
                does on coldboot (x0 = 0). Otherwise nothing.
                A start from scratch is under a watchdog (30s, restarted by each of its secure monitor calls for its
                first 90s) until DisarmAlternateBootWatchdog (a configuration item, once it's seen up): a hang, or not
                coming up, resets the console.
            */
            static bool ArmSwap();
            /*
                Development aid, to see which part of a switch back breaks the wake, without the other instance in
                between: the next deep sleep saves the running instance's RAM into its swap file and
                    - SelfSwap_Resume: restores it from there and wakes it the way a switch back to it does (secure
                      monitor calls redone, its resume entry given);
                    - SelfSwap_Restore: restores it, and it wakes up as usual;
                    - SelfSwap_SaveOnly: that's all, it wakes up as usual.
            */
            //  - SelfSwap_ResumeNoReplay: as SelfSwap_Resume, the secure monitor calls left as they are.
            enum SelfSwapMode : u32 { SelfSwap_Resume = 1, SelfSwap_Restore = 2, SelfSwap_SaveOnly = 3, SelfSwap_ResumeNoReplay = 4 };
            static bool ArmSelfSwap(SelfSwapMode mode);
            static void OnSystemSuspend(const ExceptionStackFrame *frame);
            static std::optional<std::pair<uintptr_t, u64>> OnWake();
            static void DisarmAlternateBootWatchdog();

            /*
                Development aid (BOOT_WATCH=1 builds): the booted instance's coldboot watched as the other's boot is (see
                SampleAlternateBoot): where its cores are, every 10s, and if it isn't up after 60s, our log to the SD card
                (the booted instance's swap file) before the watchdog resets the console. Boot core, before it starts.
                Up: when the host says (configuration item 65130, see BootProfile), EndColdbootWatch.
            */
            static void WatchColdboot();
            static void EndColdbootWatch();

            // Any core, on every interrupt the hypervisor takes (acknowledged), with the interrupted guest's frame:
            // while the other instance's boot is watched, where each core of it is and how many interrupts it took
            // (logged every 10s), and our log to the SD card if it's not up after 25s
            static void SampleAlternateBoot(const ExceptionStackFrame *frame, u32 irqId);

            // The hypervisor timer's interrupt (its own handler, on its core): while an instance's boot or resume is
            // watched, again in a second, so that SampleAlternateBoot runs even when its cores take no interrupt
            static void OnHeartbeat();

            // Around every secure monitor call the primary guest makes that we pass on (on its core, the guest's frame):
            // while the other instance's boot is watched, a call the secure monitor never returns from (it stops on
            // its own errors when there's a hypervisor) is seen by SampleAlternateBoot on the other cores, which logs
            // it and saves our log to the SD card without the stuck core.
            static void NoteSmcForwarded(const ExceptionStackFrame *frame, u32 smcId, u32 functionId);
            static void NoteSmcReturned();

            // Development aid: the primary guest's writes to the I2C controllers (PMIC, CPU/GPU regulators, charger,
            // fuel gauge), CL-DVFS and the clock and reset controller, trapped (see the platform's stage 2), before
            // they're passed on: logged while the other instance's boot is watched (I2C: a line a packet). Done: after
            // it, how long it took (logged if long, for either instance).
            static void NoteDeviceWrite(uintptr_t address, size_t size, u32 value);
            static void NoteDeviceWriteDone(uintptr_t address, u64 ticks);

            // The power key lie: the primary guest's writes and reads of I2C5's registers (the PMIC's bus; offset in the
            // controller), trapped (see the platform's stage 2). After a swap's auto-wake (see OnSystemSuspend), a resumed
            // instance's first reads of the PMIC's interrupt status (top level, on/off) say its power key was pressed:
            // Horizon only wakes up fully on that (else, a background wake: the screen stays off).
            static void NotePmicBusWrite(uintptr_t offset, u32 value);
            static u32 FilterPmicBusRead(uintptr_t offset, u32 value);

            // For the primary guest's secure monitor calls (smcId: the immediate; functionId with bits 8-15 cleared,
            // as the trap handler has it): while the other instance runs,
            // answers what the secure monitor, configured for the booted one, would get wrong, i.e. what it says
            // about emuMMC (config items ExosphereAllowCalWrites and ExosphereEmummcType, GetEmummcConfig), and what it
            // only takes once per coldboot (setting ExosphereApiVersion: accepted, the booted instance set the same).
            // Returns whether it did (frame updated, instruction not skipped).
            static bool HandleSecureMonitorCall(ExceptionStackFrame *frame, u32 smcId, u32 functionId);

            /*
                What the code we put into both instances' FS (see emummc) and their kernel (mesosphere) tell us, from
                the primary guest (secure monitor calls, x0 = function id; they return x0 = 0):
                    - FsSleep:    x0 = 0xC6000010, x1 = 0 if FS dropped its SD caches and powered the card down on its
                                  way to sleep (so that the other instance may use the card), else why not.
                    - FsWake:     x0 = 0xC6000011, x1 = 0 if FS took the card back on wake and found it as it left it,
                                  else what it found and did.
                    - Log:        x0 = 0xC6000012, x1 to x6 = up to 48 characters for our log (NUL-padded).
                    - FreeMemory: x0 = 0xC6000013, from the kernel on its way to deep sleep, the other cores off: x1 =
                                  physical address of a bitmap, bit N set when the x3 bytes at x2 + N * x3 are free (their
                                  contents don't matter), x4 = its number of bits. For that sleep only.
                    - SleepRequest: x0 = 0xC6000014, from ams.mitm (its bpc mitm, see there), which polls it: returns
                                  x1 = 1 once after the guest menu chose to switch (the power button to press for
                                  Horizon: it sleeps, and the instances switch), else 0.
                    - Note:       x0 = 0xC6000015, from any process (ams.mitm, development aids): x1 = up to 8
                                  characters, x2 to x4 = values, for our log (with the process' id).
                Whether hot swap is on, FS asks with configuration item HotSwapConfigItem (bit 0 of the answer).
            */
            static constexpr u32 FsSleepFunctionId    = 0xC6000010;
            static constexpr u32 FsWakeFunctionId     = 0xC6000011;
            static constexpr u32 LogFunctionId        = 0xC6000012;
            static constexpr u32 FreeMemoryFunctionId = 0xC6000013;
            static constexpr u32 SleepRequestFunctionId = 0xC6000014;
            static constexpr u32 NoteFunctionId       = 0xC6000015;
            static constexpr u64 HotSwapConfigItem = 65103;

            static bool IsHotSwapFunction(u32 functionId)
            {
                return functionId >= FsSleepFunctionId && functionId <= NoteFunctionId;
            }

            static void HandleCall(ExceptionStackFrame *frame, u32 functionId);

            // A FreeMemory call's report (see above), as the kernel gave it
            struct FreeMemoryReport {
                uintptr_t bitmapAddress;
                uintptr_t base;
                size_t blockSize;
                size_t numBlocks;
            };

            // What FS reported on its way to the sleep we're waking from: 0 if it's safe to let the other instance
            // have the SD card, empty if it said nothing (hot swap not set up in that FS)
            static std::optional<u64> GetFsSleepResult();
    };

}
