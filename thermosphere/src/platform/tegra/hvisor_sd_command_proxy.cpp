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

#include <mutex>

#include "hvisor_sd_command_proxy.hpp"
#include "../../hvisor_memory_map.hpp"
#include "../../hvisor_synchronization.hpp"
#include "../../hvisor_hot_swap.hpp"

namespace ams::hvisor::platform {

    namespace {

        // SD host controller registers, from each controller's start
        constexpr size_t ControllerSize      = 0x200;
        constexpr size_t ArgumentOffset      = 0x08;  // 32-bit
        constexpr size_t TransferModeOffset  = 0x0C;  // 16-bit, followed by the command register
        constexpr size_t CommandOffset       = 0x0E;  // 16-bit, command index in bits 8 to 13
        constexpr size_t HostControlOffset   = 0x28;  // 8-bit, then power control (8-bit), the bus power in bit 0
        constexpr size_t PowerControlOffset  = 0x29;
        constexpr size_t ClockControlOffset  = 0x2C;  // 16-bit
        constexpr size_t HostControl2Offset  = 0x3E;  // 16-bit
        constexpr size_t VendorClockCntrlOffset   = 0x100;
        constexpr size_t VendorTuningCntrl0Offset = 0x1C0;
        constexpr u8 PowerControlBusPower    = BIT(0);

        // Commands whose argument has the RCA in bits 16 to 31: SELECT/DESELECT_CARD, SEND_CSD, SEND_CID,
        // SEND_STATUS, GO_INACTIVE_STATE, APP_CMD
        constexpr bool IsAddressedCommand(u32 index)
        {
            return index == 7 || index == 9 || index == 10 || index == 13 || index == 15 || index == 55;
        }

        // Commands after which Horizon learns the card's address itself: GO_IDLE_STATE, SEND_RELATIVE_ADDR
        constexpr bool IsIdentificationCommand(u32 index)
        {
            return index == 0 || index == 3;
        }

        // Mapped again on every boot
        constinit uintptr_t g_registers = 0;

        // Kept across deep sleep (.bss is only cleared on coldboot)
        constinit Spinlock g_lock{};
        u32 g_guestArgument;            // the last argument Horizon wrote, for the SD card's controller
        std::optional<u16> g_guestRca;
        std::optional<u16> g_cardRca;   // where Horizon's commands go, when we've moved the card
        std::optional<SdCommandProxy::GuestSleepRegisters> g_guestSleepRegisters;

        template<typename T>
        T ReadRegister(size_t offset)
        {
            return *reinterpret_cast<volatile T *>(g_registers + offset);
        }

        void WriteRegister(size_t offset, size_t size, u32 value)
        {
            const uintptr_t va = g_registers + offset;
            switch (size) {
                case 1: *reinterpret_cast<volatile u8 *>(va) = static_cast<u8>(value); break;
                case 2: *reinterpret_cast<volatile u16 *>(va) = static_cast<u16>(value); break;
                default: *reinterpret_cast<volatile u32 *>(va) = value; break;
            }
        }

        // Horizon is about to send a command to the SD card (the argument register is already written)
        void OnSdCommand(u32 index)
        {
            if (IsIdentificationCommand(index)) {
                g_guestRca.reset();
                g_cardRca.reset();
                return;
            }

            const u16 rca = static_cast<u16>(g_guestArgument >> 16);
            if (!IsAddressedCommand(index) || rca == 0) {
                // Not addressed, or CMD7 deselecting
                return;
            }

            g_guestRca = rca;
            if (g_cardRca.has_value() && *g_cardRca != rca) {
                WriteRegister(ArgumentOffset, 4, (static_cast<u32>(*g_cardRca) << 16) | (g_guestArgument & 0xFFFF));
            }
        }

        // Horizon writes newPowerControl to the power control register: the controller is clocked and out of reset
        void OnPowerControlWrite(u8 newPowerControl)
        {
            const u8 powerControl = ReadRegister<u8>(PowerControlOffset);
            if ((newPowerControl & PowerControlBusPower) != 0) {
                g_guestSleepRegisters.reset();
            } else if ((powerControl & PowerControlBusPower) != 0) {
                g_guestSleepRegisters = SdCommandProxy::GuestSleepRegisters{
                    .hostControl        = ReadRegister<u8>(HostControlOffset),
                    .powerControl       = powerControl,
                    .clockControl       = ReadRegister<u16>(ClockControlOffset),
                    .hostControl2       = ReadRegister<u16>(HostControl2Offset),
                    .vendorClockCntrl   = ReadRegister<u32>(VendorClockCntrlOffset),
                    .vendorTuningCntrl0 = ReadRegister<u32>(VendorTuningCntrl0Offset),
                };
            }
        }

        /*
            Hot swap development aid: Horizon's commands to the eMMC (SDMMC4, the 4th controller in our page) but for the
            reads, writes and status polls (only counted), and its power control writes: to see what its FS does to the
            eMMC around deep sleep (going to sleep, on wake) and on coldboot.
        */
        constexpr size_t MmcControllerOffset = 3 * ControllerSize;
        u32 g_mmcArgument;
        u32 g_mmcDataCommands;

        void TraceMmcWrite(size_t offset, size_t size, u32 value)
        {
            std::optional<u32> index;
            if (offset == ArgumentOffset && size == 4) {
                g_mmcArgument = value;
            } else if (offset == CommandOffset && size == 2) {
                index = (value >> 8) & 0x3F;
            } else if (offset == TransferModeOffset && size == 4) {
                index = (value >> 24) & 0x3F;
            } else if (offset == PowerControlOffset && size == 1) {
                DEBUG("EL2: eMMC trace: power control 0x%x (%u data commands so far)\n", value & 0xFF, g_mmcDataCommands);
            } else if (offset == HostControlOffset && (size == 2 || size == 4)) {
                if (((value >> 8) & 0xFF) != ReadRegister<u8>(MmcControllerOffset + PowerControlOffset)) {
                    DEBUG("EL2: eMMC trace: power control 0x%x (%u data commands so far)\n", (value >> 8) & 0xFF, g_mmcDataCommands);
                }
            }
            if (!index.has_value()) {
                return;
            }
            const bool data = *index == 12 || *index == 13 || *index == 17 || *index == 18 || *index == 23 || *index == 24 || *index == 25;
            if (data) {
                g_mmcDataCommands++;
                // The other instance is emuMMC: a write to the real eMMC is a bug (the booted one's system is there)
                if ((*index == 24 || *index == 25) && HotSwap::IsAlternateInstanceRunning()) {
                    DEBUG("EL2: eMMC trace: other instance writes! CMD%u argument 0x%08x\n", *index, g_mmcArgument);
                }
            } else {
                DEBUG("EL2: eMMC trace: CMD%u argument 0x%08x (%u data commands so far)\n", *index, g_mmcArgument, g_mmcDataCommands);
            }
        }

    }

    void SdCommandProxy::MapRegisters()
    {
        g_registers = MemoryMap::MapPlatformMmio(RegistersPhysicalAddress, RegistersSize);
    }

    bool SdCommandProxy::HandleWrite(uintptr_t address, size_t size, u32 value)
    {
        if (address < RegistersPhysicalAddress || address + size > RegistersPhysicalAddress + RegistersSize) {
            return false;
        }

        const size_t offset = address - RegistersPhysicalAddress;
        if (offset >= ControllerSize) {
            // The other controllers (game card, eMMC): as they are
            if (offset >= MmcControllerOffset) {
                TraceMmcWrite(offset - MmcControllerOffset, size, value);
            }
            WriteRegister(offset, size, value);
            return true;
        }

        std::scoped_lock lk{g_lock};
        if (offset == ArgumentOffset && size == 4) {
            g_guestArgument = value;
        } else if (offset == CommandOffset && size == 2) {
            OnSdCommand((value >> 8) & 0x3F);
        } else if (offset == TransferModeOffset && size == 4) {
            OnSdCommand((value >> 24) & 0x3F);
        } else if (offset == PowerControlOffset && size == 1) {
            OnPowerControlWrite(static_cast<u8>(value));
        } else if (offset == HostControlOffset && (size == 2 || size == 4)) {
            OnPowerControlWrite(static_cast<u8>(value >> 8));
        }
        WriteRegister(offset, size, value);
        return true;
    }

    std::optional<u16> SdCommandProxy::GetGuestRca()
    {
        std::scoped_lock lk{g_lock};
        return g_guestRca;
    }

    void SdCommandProxy::SetCardRca(u16 cardRca)
    {
        std::scoped_lock lk{g_lock};
        g_cardRca = cardRca;
    }

    std::optional<SdCommandProxy::GuestSleepRegisters> SdCommandProxy::GetGuestSleepRegisters()
    {
        std::scoped_lock lk{g_lock};
        return g_guestSleepRegisters;
    }

    void SdCommandProxy::Reset()
    {
        std::scoped_lock lk{g_lock};
        g_guestArgument = 0;
        g_guestRca.reset();
        g_cardRca.reset();
        g_guestSleepRegisters.reset();
    }

}
