/*
 * Copyright (c) 2019-2020 Atmosphère-NX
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
#include "../../hvisor_guest_config.hpp"
#include "../../hvisor_screen.hpp"
#include "../../drivers/arm/hvisor_drivers_arm_pl011.hpp"

/* QEMU "virt" machine, GICv2. See hvisor_platform.hpp for the interface. */

namespace ams::hvisor::platform {

    constexpr inline uintptr_t GicdPhysicalAddress = 0x08000000ul;
    constexpr inline uintptr_t GiccPhysicalAddress = 0x08010000ul;
    constexpr inline uintptr_t GichPhysicalAddress = 0x08030000ul;
    constexpr inline uintptr_t GicvPhysicalAddress = 0x08040000ul;

    constexpr inline u32 MaintenanceIrqId           = 25;
    constexpr inline u32 HypervisorTimerIrqId       = 26;
    constexpr inline u32 GuestVirtualTimerIrqId     = 27;
    constexpr inline u32 GuestPhysicalTimerIrqId    = 30;

    /* QEMU advertises 44-bit PAs, we only use 39 of them to avoid level 0 tables. */
    constexpr inline u32 Stage2AddressSpaceSize = 39;

    constexpr inline u32 DefaultUartId      = 0;
    constexpr inline u32 DefaultUartFlags   = 0;
    constexpr inline u32 NumUarts           = 1;

    using Uart = drivers::arm::PL011;

    void MapDevices();

    Uart &GetUart(u32 id);
    u32 GetUartIrqId(u32 id);
    void InitializeUart(u32 id, u32 baudRate, u32 flags);

    uintptr_t ConfigureStage2();
    u64 *GetPrimaryStage2Table(uintptr_t pa);
    GuestConfig GetSecondaryGuestConfig(u32 id);
    // The secondary guests always exist here. What they run is loaded along with the primary guest's kernel,
    // through semihosting (see hvisor_main.cpp), as we're only ever run under a debugger.
    constexpr bool AreSecondaryGuestsPresent()      { return true; }
    inline void LoadSecondaryGuests()               {}
    bool IsPrimaryGuestRam(uintptr_t address, size_t size);
    // No buttons: only the time limit or the secondary guest resume the primary one
    constexpr bool IsResumeButtonComboHeld()        { return false; }
    // No emulated device for the primary guest
    constexpr bool WritePrimaryGuestDeviceRegister(uintptr_t, size_t, u32) { return false; }
    constexpr bool ReadPrimaryGuestDeviceRegister(uintptr_t, size_t, u32 *) { return false; }
    // No screen
    constexpr bool CaptureScreen(Screen &)          { return false; }
    inline std::optional<uintptr_t> GetScreenPage(size_t) { return {}; }

}
