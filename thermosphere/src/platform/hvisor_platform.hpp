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

/*
    Every platform header defines, in ams::hvisor::platform:

        Constants:
            uintptr_t GicdPhysicalAddress, GiccPhysicalAddress, GichPhysicalAddress, GicvPhysicalAddress
            u32 MaintenanceIrqId, HypervisorTimerIrqId, GuestVirtualTimerIrqId, GuestPhysicalTimerIrqId
            u32 Stage2AddressSpaceSize
            u32 DefaultUartId, DefaultUartFlags, NumUarts

        Types:
            Uart: driver class with WriteData, ReadData, ReadDataMax, ReadDataUntil, SetRxInterruptEnabled

        Functions:
            void MapDevices();
                Boot core only, once per coldboot: maps the MMIO the hypervisor itself uses.
                The caller invalidates the EL2 TLB afterwards.
            Uart &GetUart(u32 id);
            u32 GetUartIrqId(u32 id);
            void InitializeUart(u32 id, u32 baudRate, u32 flags);
            uintptr_t ConfigureStage2();
                Builds (boot core only) the stage 2 translation tables of the primary guest, returns their
                physical address. Interrupts must be masked.
            u64 *GetPrimaryStage2Table(uintptr_t pa);
                One of those tables (any level), by its physical address; nullptr if none of them is there.
                Interrupts must be masked.
            GuestConfig GetSecondaryGuestConfig(u32 id);
                Describes secondary guest number id (1 <= id < MAX_GUEST), see hvisor_guest_config.hpp.
                Putting what the guest runs in its memory is up to the platform (or the boot chain) as well.
            bool AreSecondaryGuestsPresent();
                Whether the secondary guests can be started (on some platforms, the boot chain decides).
            void LoadSecondaryGuests();
                Boot core only, coldboot only, before any guest runs: puts in the secondary guests' memory
                whatever the boot chain left elsewhere for them.
            bool IsPrimaryGuestRam(uintptr_t address, size_t size);
                Whether [address, address + size) is all RAM the primary guest is allowed to use, nothing of
                the hypervisor's or another guest's.
            bool WritePrimaryGuestDeviceRegister(uintptr_t address, size_t size, u32 value);
                A write of the primary guest which its stage 2 traps, to [address, address + size) (physical,
                size 1, 2 or 4): returns whether the platform handled it (a device of the primary guest's it watches).
            bool ReadPrimaryGuestDeviceRegister(uintptr_t address, size_t size, u32 *outValue);
                The same for a read: returns whether the platform handled it (*outValue: what the guest reads).
            bool IsResumeButtonComboHeld();
                Whether the user is holding the buttons which resume the primary guest when it is paused
                (see GuestPause).
            bool CaptureScreen(Screen &screen);
                Only while the primary guest is paused: describes the image the panel shows (see hvisor_screen.hpp),
                which the primary guest left there, and finds where it is in memory, for GetScreenPage. False if
                there's none we can draw in (screen off, unknown layout, not all of it the primary guest's).
            std::optional<uintptr_t> GetScreenPage(size_t offset);
                The physical address of the page at offset in that image, as of the last CaptureScreen.
*/

#if defined(PLATFORM_QEMU)
#include "qemu/hvisor_platform_qemu.hpp"
#elif defined(PLATFORM_TEGRA)
#include "tegra/hvisor_platform_tegra.hpp"
#else
#error "Error: platform not defined"
#endif
