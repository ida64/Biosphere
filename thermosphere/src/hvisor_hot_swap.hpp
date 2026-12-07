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
                Development aid, until the instances' RAM is saved and restored around their switch: the other instance
                starts from scratch at the next wake, the one now running is lost (it needs a reboot to come back).
                ArmAlternateBoot: from the primary guest (a configuration item, see hvisor_traps_smc.cpp); returns
                whether it will happen (an image is available, the other instance isn't running already).
                StartArmedAlternateInstance: boot core, on wake, before the primary guest resumes; if armed, puts the
                other instance's kernel in place, as the secure monitor does on coldboot, and returns its entrypoint
                (to enter at EL1 with x0 = 0, as on coldboot); otherwise nothing. Under a watchdog (30s, restarted by
                each of its secure monitor calls for its first 90s) until DisarmAlternateBootWatchdog (a configuration
                item, once it's seen up): a hang, or not coming up, resets the console.
            */
            static bool ArmAlternateBoot();
            static std::optional<uintptr_t> StartArmedAlternateInstance();
            static void DisarmAlternateBootWatchdog();

            // Any core, on every interrupt the hypervisor takes (acknowledged), with the interrupted guest's frame:
            // while the other instance's boot is watched, where each core of it is and how many interrupts it took
            // (logged every 10s), and our log to the SD card if it's not up after 25s
            static void SampleAlternateBoot(const ExceptionStackFrame *frame, u32 irqId);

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

            // For the primary guest's secure monitor calls (smcId: the immediate; functionId with bits 8-15 cleared,
            // as the trap handler has it): while the other instance runs,
            // answers what the secure monitor, configured for the booted one, would get wrong, i.e. what it says
            // about emuMMC (config items ExosphereAllowCalWrites and ExosphereEmummcType, GetEmummcConfig), and what it
            // only takes once per coldboot (setting ExosphereApiVersion: accepted, the booted instance set the same).
            // Returns whether it did (frame updated, instruction not skipped).
            static bool HandleSecureMonitorCall(ExceptionStackFrame *frame, u32 smcId, u32 functionId);

            /*
                What the code we put into both instances' FS (see emummc) tells us, from the primary guest (secure
                monitor calls from FS, x0 = function id; they return x0 = 0):
                    - FsSleep:  x0 = 0xC6000010, x1 = 0 if FS dropped its SD caches and powered the card down on its
                                way to sleep (so that the other instance may use the card), else why not.
                    - FsWake:   x0 = 0xC6000011, x1 = 0 if FS took the card back on wake and found it as it left it,
                                else what it found and did.
                    - Log:      x0 = 0xC6000012, x1 to x6 = up to 48 characters for our log (NUL-padded).
                Whether hot swap is on, FS asks with configuration item HotSwapConfigItem (bit 0 of the answer).
            */
            static constexpr u32 FsSleepFunctionId = 0xC6000010;
            static constexpr u32 FsWakeFunctionId  = 0xC6000011;
            static constexpr u32 LogFunctionId     = 0xC6000012;
            static constexpr u64 HotSwapConfigItem = 65103;

            static bool IsFsFunction(u32 functionId)
            {
                return functionId >= FsSleepFunctionId && functionId <= LogFunctionId;
            }

            static void HandleFsCall(ExceptionStackFrame *frame, u32 functionId);

            // What FS reported on its way to the sleep we're waking from: 0 if it's safe to let the other instance
            // have the SD card, empty if it said nothing (hot swap not set up in that FS)
            static std::optional<u64> GetFsSleepResult();
    };

}
