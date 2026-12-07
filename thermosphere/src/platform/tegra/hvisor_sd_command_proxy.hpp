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

namespace ams::hvisor::platform {

    /*
        The primary guest's SD controllers, as it sees them: the real ones, but for the SD card's address.

        An SD card chooses its relative card address (RCA) itself when it's identified (CMD3), and Horizon keeps the
        one it got: waking up from deep sleep, it doesn't identify the card again, it checks it with CMD13 at that
        address, and takes the card for removed if it doesn't answer. Whoever identifies the card in between (us,
        the other Horizon instance) may get another address. So we trap Horizon's writes to the SD controllers'
        registers (their page is read-only in its stage 2: reads, and the controllers' DMA, go straight to the
        hardware), and rewrite the address in the argument of the commands which carry one to the card's, from the
        moment we hand the card back (SetCardRca) until Horizon identifies the card again itself (CMD0, CMD3).
    */
    class SdCommandProxy final {
        public:
            // SDMMC1 (the SD card's) to SDMMC4, 0x200 bytes of registers each
            static constexpr uintptr_t RegistersPhysicalAddress = 0x700B0000;
            static constexpr size_t RegistersSize = 0x1000;

            // Boot core, on every boot (the mapping doesn't survive deep sleep; what we know of the card does)
            static void MapRegisters();

            // A write of the primary guest to [address, address + size) (trapped): returns whether it was ours
            static bool HandleWrite(uintptr_t address, size_t size, u32 value);

            // The address Horizon last sent the SD card a command with (none: not since it identified the card)
            static std::optional<u16> GetGuestRca();

            // We leave the card selected at that address: Horizon's commands go there from now on
            static void SetCardRca(u16 cardRca);

            /*
                The SD card's controller as Horizon's driver had it set up when it last turned the bus power off, read right
                before that write: what its wake-up path restores (sdmmc PutToSleep/Awaken). Empty once it turns it on again.
            */
            struct GuestSleepRegisters {
                u8 hostControl;
                u8 powerControl;
                u16 clockControl;
                u16 hostControl2;
                u32 vendorClockCntrl;
                u32 vendorTuningCntrl0;
            };
            static std::optional<GuestSleepRegisters> GetGuestSleepRegisters();

            // Another Horizon instance starts from scratch: nothing we know of the card's address or setup is its
            static void Reset();
    };

}
