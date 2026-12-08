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

#include "hvisor_platform_qemu.hpp"

#include "../../hvisor_core_context.hpp"
#include "../../hvisor_memory_map.hpp"
#include "../../hvisor_guest_image.hpp"
#include "../../cpu/hvisor_cpu_mmu.hpp"

namespace ams::hvisor::platform {

    namespace {

        constexpr uintptr_t UartPhysicalAddress = 0x09000000ul;
        constexpr u32 UartIrqId = 32 + 1;

        /* QEMU's PL011 model ignores the baud rate divisor, the value doesn't matter. */
        constexpr u32 UartClockRate = 1;

        /* All of the GIC lives in the same 2MB region. */
        constexpr uintptr_t GicRegionPhysicalAddress = 0x08000000ul;
        constexpr size_t GicFrameSize = 0x10000ul;

        using Stage2L1Builder = cpu::MmuTableBuilder<1, Stage2AddressSpaceSize, true>;
        using Stage2L2Builder = Stage2L1Builder::NextLevelBuilder;
        using Stage2L3Builder = Stage2L2Builder::NextLevelBuilder;

        TEMPORARY alignas(0x1000) u64 g_vttblL1[Stage2L1Builder::tableSize];
        TEMPORARY alignas(0x1000) u64 g_vttblL2Mmio[Stage2L2Builder::tableSize];
        TEMPORARY alignas(0x1000) u64 g_vttblL3Gic[Stage2L3Builder::tableSize];

        constinit Uart g_uart{};

    }

    void MapDevices()
    {
        g_uart.SetRegisterBase(MemoryMap::MapPlatformMmio(UartPhysicalAddress, 0x1000));
    }

    Uart &GetUart(u32 id)
    {
        ENSURE(id < NumUarts);
        return g_uart;
    }

    u32 GetUartIrqId(u32 id)
    {
        ENSURE(id < NumUarts);
        return UartIrqId;
    }

    void InitializeUart(u32 id, u32 baudRate, u32 flags)
    {
        static_cast<void>(flags);
        GetUart(id).Initialize(baudRate, UartClockRate);
    }

    GuestConfig GetSecondaryGuestConfig(u32 id)
    {
        // What a secondary guest sees mirrors what the primary one does: its RAM where the kernel we load
        // expects to run from (see LoadKernelsViaSemihosting), its console where the UART is.
        // The memory itself comes from the top of the RAM (we assume 1GB): 64MB per guest.
        constexpr uintptr_t ramIpa = 0x60000000ul;
        constexpr size_t ramSize = 0x04000000ul;
        constexpr uintptr_t firstRamPa = 0x70000000ul;
        constexpr uintptr_t ramEndPa = 0x80000000ul;

        const uintptr_t ramPa = firstRamPa + (id - 1) * ramSize;
        ENSURE(id >= 1 && ramPa + ramSize <= ramEndPa);

        return GuestConfig{
            .entrypoint = ramIpa + RawImageOffset, // until LoadKernelsViaSemihosting
            .argument   = 0,
            .ramIpa     = ramIpa,
            .ramPa      = ramPa,
            .ramSize    = ramSize,
            .consoleIpa = UartPhysicalAddress,
        };
    }

    bool IsPrimaryGuestRam(uintptr_t address, size_t size)
    {
        // RAM below the secondary guests' (see above). Not that we protect anything from the primary guest here.
        constexpr uintptr_t ramStart = 0x40000000ul;
        constexpr uintptr_t ramEnd = 0x70000000ul;
        return address >= ramStart && address <= ramEnd && size <= ramEnd - address;
    }

    uintptr_t ConfigureStage2()
    {
        using namespace cpu;

        constexpr u64 unchangedAttribs = MMU_S2AP_RW | MMU_MEMATTR_UNCHANGED | MMU_INNER_SHAREABLE;
        constexpr u64 deviceAttribs    = MMU_XN | MMU_S2AP_RW | MMU_MEMATTR_DEVICE_NGNRE | MMU_INNER_SHAREABLE;

        if (currentCoreCtx->IsBootCore()) {
            /* Identity-map everything, then punch a hole for the GIC. */
            Stage2L1Builder l1{g_vttblL1};
            l1.InitializeTable();
            l1.MapBlockRange(0, 0, BITL(Stage2AddressSpaceSize), unchangedAttribs);

            Stage2L2Builder l2 = l1.MapTable(0, g_vttblL2Mmio);
            l2.InitializeTable();
            l2.MapBlockRange(0, 0, Stage2L1Builder::blockSize, unchangedAttribs);

            Stage2L3Builder l3 = l2.MapTable(GicRegionPhysicalAddress, g_vttblL3Gic);
            l3.InitializeTable();
            l3.MapBlockRange(GicRegionPhysicalAddress, GicRegionPhysicalAddress, Stage2L2Builder::blockSize, unchangedAttribs);

            /* GICD -> trapped, GICC -> virtual CPU interface, GICH and GICV -> access denied. */
            l3.UnmapRange(GicdPhysicalAddress, GicFrameSize);
            l3.UnmapRange(GichPhysicalAddress, GicFrameSize);
            l3.UnmapRange(GicvPhysicalAddress, GicFrameSize);
            l3.MapBlockRange(GiccPhysicalAddress, GicvPhysicalAddress, GicFrameSize, deviceAttribs);
        }

        return Va2Pa(g_vttblL1);
    }

    u64 *GetPrimaryStage2Table(uintptr_t pa)
    {
        for (u64 *table : {g_vttblL1, g_vttblL2Mmio, g_vttblL3Gic}) {
            if (cpu::Va2Pa(table) == pa) {
                return table;
            }
        }
        return nullptr;
    }

}
