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

#include <vapours/results.hpp>
#include <vapours/sdmmc.hpp>

#if defined(PLATFORM_TEGRA_T210_NINTENDO)

/*
    What libvapours' sdmmc expects from its environment (dd::QueryIoMapping, register and cache helpers,
    util microsecond timer, its SD card port objects), and the few things hvisor_sd_card.cpp needs from the
    driver's internals. Only for hvisor_sd_card.cpp.
*/

namespace ams::hvisor::platform::sd_card_glue {

    // Puts the driver back in the state it is in before its first use, and restarts its microsecond clock
    // (which only wraps 71 minutes later). Its global state does not survive deep sleep nor any earlier use:
    // it's all cleared (see linker.ld), then its SD card port objects are constructed anew.
    void ResetDriverState();

    // Through the secure monitor (smc ReadWriteRegister), as Horizon's kernel does it: the PMC and the memory
    // controller are only accessible from the secure world. Mask 0 reads. Nothing if the secure monitor refused.
    std::optional<u32> AccessSecureRegister(uintptr_t address, u32 mask = 0, u32 value = 0);

    // Powers the card off as the driver does it when shutting it down (I/O at 1.8V first, LDO2 off, then the
    // 3.3V supply, then the I/O rail), whatever state it's in: the driver itself always assumes it's off to begin with.
    void PowerOffCard();

    Result GetRca(u16 *out);

    /*
        Takes over the card as Horizon's driver put it to sleep (sdmmc::PutSdCardToSleep: still powered and selected at
        rca; controller in reset) and wakes it up the way that driver does on wake (SdmmcController::Awaken with what it
        had set up, then CMD13 at rca), from a reset driver state; SDHC/SDXC only. *outDeviceStatus: the card's answer.
        sdmmc::PutSdCardToSleep puts it back to sleep, as Horizon's driver does, whatever this returned.
    */
    Result AwakenSleepingCard(
        u32 *outDeviceStatus, u16 rca, u32 sectorCount, sdmmc::BusPower busPower, sdmmc::BusWidth busWidth,
        sdmmc::SpeedMode speedMode, u8 tapValue
    );

}

#endif
