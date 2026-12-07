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

#include "../../defines.hpp"
#include "../../hvisor_hot_swap.hpp"

#include <vapours/results.hpp>

#if defined(PLATFORM_TEGRA_T210_NINTENDO)

/*
    The SD card (SDMMC1), for the hypervisor's own use while all of Horizon is asleep: on the boot core, the
    other cores off, interrupts masked, before the primary guest resumes from deep sleep (SC7), or at the last step on
    its way there (see RunSleepEntryTest). This is Atmosphère's sdmmc driver (libvapours), as fusee and exosphere use it:
    polling, no OS, UHS-I (SDR104 at best).

    DMA: the controller is given the buffer's address as is (no SMMU: it is off and SDMMC1 bypasses it until
    Horizon's kernel restores it on wake). While a session is open, the 1GB blocks of DRAM in use are identity-mapped
    at EL2 (normal non-cacheable memory: nothing of the guests' RAM gets into the caches), so that buffer addresses
    are physical addresses; the driver's cache maintenance by address then acts on those. Buffers can be:
        - anywhere in the primary guest's DRAM (the swap DMAs straight from/to guest RAM);
        - in the DMA window at the end of the memory set aside for us (see hvisor_boot_info.hpp), the only part of
          it devices can reach. The driver's own work buffer is there; what is read back from it is untrusted.

    What Horizon finds after Finalize (see Finalize and hvisor_sd_card.cpp) depends on what its driver expects:
        - FinalState::Selected: the card powered, initialized and selected (transfer state), 1.8V signalling, 4-bit
          bus, the best speed mode, as Horizon's driver leaves it when putting it to sleep (sdmmc::PutSdCardToSleep).
          Horizon's unmodified driver doesn't initialize the card again on wake: it only checks it with CMD13 under
          the RCA it got itself, and reports the card as removed if that fails. The card may hand out another RCA
          now: Finalize tells SdCommandProxy, which rewrites Horizon's commands to the card's RCA.
        - FinalState::PoweredOff: as Horizon's driver leaves it after sdmmc::Deactivate: host shut down, the card's
          supply (POW_SD_EN, LDO2) and the SDMMC1 I/O rail off. For a Horizon whose driver deactivates the card
          before deep sleep and activates it again (new identification) on wake.
    Either way: the controller held in reset with its clock off, as deep sleep leaves it; PLLC4, the SDMMC1 and
    legacy TM clocks, I2C5, the SDMMC1 pins' pinmux, pad configuration and GPIO configuration as they were found.
*/

namespace ams::hvisor::platform {

    class SdCard final {
        public:
            static constexpr size_t SectorSize = 512;

            enum class FinalState {
                Selected,
                PoweredOff,
            };

            // Speed modes, as sdmmc::SpeedMode
            enum class SpeedMode : u32 {
                DefaultSpeed    = 6,
                HighSpeed       = 7,
                Sdr12           = 8,
                Sdr25           = 9,
                Sdr50           = 10,
                Sdr104          = 11,
                Ddr50           = 12,
            };

        public:
            constexpr SdCard() = delete;

            // Power-cycles the card (whatever state Horizon left it in) and initializes it from scratch: pinmux,
            // power (PMIC LDO2 over I2C5, 3.3V then 1.8V signalling), clocks (PLLC4 for SDR104), the best speed mode.
            static Result Initialize();

            // Power-cycles and initializes the card again (Initialize must have succeeded): the card hands out its RCA again.
            static Result Restart();

            static u32 GetSectorCount();
            static SpeedMode GetSpeedMode();
            static const char *GetSpeedModeName();
            static u16 GetRca();

            // count sectors from/to physicalAddress (8-byte aligned, in DRAM: the primary guest's, or the DMA window).
            static Result Read(u32 sector, u32 count, uintptr_t physicalAddress);
            static Result Write(u32 sector, u32 count, uintptr_t physicalAddress);

            // The DMA window (see hvisor_boot_info.hpp), past the driver's work buffer, for callers' buffers;
            // its size is 0 if the boot chain didn't set it aside (no Initialize then).
            static uintptr_t GetDmaBufferAddress();
            static size_t GetDmaBufferSize();

            /*
                Hands the card and the hardware back to Horizon in finalState (see above): with Selected, Horizon's
                commands go to the card's RCA from now on (see SdCommandProxy). Returns whether the card ends up in
                finalState.
            */
            static bool Finalize(FinalState finalState);

#if THERMOSPHERE_SD_SELFTEST
            // Boot core, before the primary guest starts or resumes. Read only. See the .cpp.
            static void RunSelfTest();

            // Boot core: logs the state of the card's supplies, pins, clocks and controller, changing nothing
            static void LogHardwareState(const char *when);

            // Any core, from a trap of the primary guest's: reads the card as Horizon has it, Horizon stopped meanwhile.
            // Read only. Returns a LiveTestResult (see the .cpp).
            static u64 RunLiveTest();

            // The same, writing a pattern into the booted instance's swap file and reading it back. LiveTestResult.
            static u64 RunLiveWriteTest();

            // The same, saving the primary guest's RAM (at most maxBytes) into that swap file and comparing. LiveTestResult.
            static u64 RunRamSaveTest(u64 maxBytes);

            // Horizon stopped meanwhile: what the primary guest's RAM holds (zero and uniform pages; LZ4 on 1GB of the
            // rest, its ratio and speed), into our log. LiveTestResult.
            static u64 RunRamContentProbe();

            // The only core left, in the primary guest's CPU_SUSPEND for deep sleep: wakes the card Horizon put to sleep,
            // reads it, puts it back to sleep, as far as the stage set says (off until then). See the .cpp.
            static void RunSleepEntryTest();

            enum SleepEntryTestStage : u32 {
                SleepEntryTestStage_Off     = 0,
                SleepEntryTestStage_Observe = 1,
                SleepEntryTestStage_Bypass  = 2,
                SleepEntryTestStage_Wake    = 3,
                SleepEntryTestStage_Header  = 4,
                SleepEntryTestStage_Read    = 5,
                SleepEntryTestStage_RoundTrip256 = 6,
                SleepEntryTestStage_RoundTripAll = 7,
            };

            // From the next deep sleep on; returns the stage set (at most SleepEntryTestStage_RoundTripAll)
            static u32 SetSleepEntryTestStage(u32 stage);

            // Any core, Horizon stopped: initializes the card from scratch (power cycle included) and saves our log
            // into the booted instance's swap file (see SaveLogToSwapFile), then powers the card off. For when the
            // console is about to be reset with no other way to keep the log (Horizon's own SD state is lost).
            static void SaveLogFromScratch();

            // From a trap of Horizon's: the same save, with the card as Horizon has it (no initialization; Horizon
            // stopped on the other cores meanwhile, and going on afterwards). Returns 0, or why it didn't (as the live
            // tests do). For saving the log again and again while a Horizon instance boots. excludedCores: not waited
            // for (stalled ones, which would never stop). coldbootArea: the booted instance's coldboot area (its saves
            // until its first sleep) instead of the other instance's boot's; both stay until saved over.
            static u64 SaveLogLive(u32 excludedCores = 0, bool coldbootArea = false);

            // From a trap of Horizon's: one of those two saved logs, read back the same way, into our log as it is
            // (the host reads it from there right after). Returns 0, or why it didn't.
            static u64 DumpSavedLog(bool coldbootArea);

            // From now on: what SaveLogToSwapFile saves starts here at the earliest (on wake: not the previous boot's
            // log, which holds the saved log it printed itself, but this boot's)
            static void MarkLogSaveStart();

            /*
                Hot swap. The last core, from Horizon's system suspend (CPU_SUSPEND at power level 2), FS's caches of the
                card dropped and the card powered down (see HotSwap's FsSleep): the RAM of the instance going to sleep
                (from its kernel's start up to what's set aside for us; saveRole: 0 for the booted instance, 1 for the
                other) into the stash, block by block, as the RAM of restoreRole, if any, comes back from it over the
                same RAM (the same role: saved, then back); what doesn't fit in the stash goes to the instance's swap
                file on the card. The card is powered down again afterwards. With freeMemory (its kernel's report for
                this sleep), the blocks free there are left out, and left as they are when it comes back.
                    - Done: as asked;
                    - NotSaved: RAM untouched (the one going to sleep wakes up as usual);
                    - Lost: neither's RAM is whole.
            */
            enum SwapResult : u32 {
                SwapResult_Done,
                SwapResult_NotSaved,
                SwapResult_Lost,
            };
            static SwapResult SwapRam(u32 saveRole, std::optional<u32> restoreRole, const HotSwap::FreeMemoryReport *freeMemory);
#endif
    };

}

#endif
