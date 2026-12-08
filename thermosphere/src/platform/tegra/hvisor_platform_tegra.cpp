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

#include "hvisor_platform_tegra.hpp"

#include "../../hvisor_core_context.hpp"
#include "../../hvisor_memory_map.hpp"
#include "../../hvisor_boot_info.hpp"
#include "../../hvisor_guest.hpp"
#include "../../hvisor_guest_image.hpp"
#include "../../cpu/hvisor_cpu_mmu.hpp"
#include "../../cpu/hvisor_cpu_instructions.hpp"
#include "../../traps/hvisor_traps_smc.hpp"
#include "../../hvisor_hot_swap.hpp"
#include "hvisor_sd_command_proxy.hpp"
#include "../../drivers/tegra/t210/hvisor_drivers_tegra_t210_car.hpp"
#include "../../drivers/tegra/t210/hvisor_drivers_tegra_t210_gpio.hpp"
#include "../../drivers/tegra/t210/hvisor_drivers_tegra_t210_pinmux.hpp"

namespace ams::hvisor::platform {

    namespace {

        using drivers::tegra::t210::Car;
        using drivers::tegra::t210::Gpio;
        using drivers::tegra::t210::Pinmux;

        constexpr uintptr_t PinmuxPhysicalAddress   = 0x70003000ul;
        constexpr uintptr_t UartPhysicalAddress     = 0x70006000ul;
        constexpr uintptr_t CarPhysicalAddress      = 0x60006000ul;
        constexpr uintptr_t GpioPhysicalAddress     = 0x6000D000ul;
        constexpr uintptr_t DisplayPhysicalAddress  = 0x54200000ul; // DISPLAY A, the panel
        constexpr size_t DisplaySize                = 0x3000ul;
        constexpr uintptr_t TimerPhysicalAddress    = 0x60005000ul; // TIMERUS, timers, watchdogs

        // Display controller registers, as word indices. The registers of windows A to C share addresses,
        // DC_CMD_DISPLAY_WINDOW_HEADER says which window they are of.
        constexpr u32 DcCmdDisplayWindowHeader      = 0x042;
        constexpr u32 DcWinWinOptions               = 0x700;
        constexpr u32 DcWinColorDepth               = 0x703;
        constexpr u32 DcWinPrescaledSize            = 0x706;
        constexpr u32 DcWinLineStride               = 0x70A;
        constexpr u32 DcWinbufStartAddr             = 0x800;
        constexpr u32 DcWinbufSurfaceKind           = 0x80B;
        constexpr u32 DcWinbufStartAddrHi           = 0x80D;
        constexpr u32 NumWindows                    = 3;

        constexpr u32 WinOptionsScanColumn          = BIT(4);
        constexpr u32 WinOptionsEnable              = BIT(30);
        constexpr u32 ColorDepthB5G6R5              = 6;
        constexpr u32 ColorDepthB8G8R8A8            = 12;
        constexpr u32 ColorDepthR8G8B8A8            = 13;
        constexpr u32 SurfaceKindPitch              = 0;
        constexpr u32 SurfaceKindBlockLinear        = 2;

        // Memory controller (SMMU) registers, as offsets. Only the secure monitor may touch them.
        constexpr uintptr_t McPhysicalAddress       = 0x70019000ul;
        constexpr u32 McSmmuConfig                  = 0x010;
        constexpr u32 McSmmuPtbAsid                 = 0x01C;
        constexpr u32 McSmmuPtbData                 = 0x020;
        constexpr u32 McSmmuDcAsid                  = 0x240;
        constexpr u32 SmmuAsidEnable                = BIT(31);
        constexpr u32 SmmuAsidMask                  = 0x7F;
        constexpr u32 SmmuPageNumberMask            = 0x3FFFFF; // 34-bit physical addresses
        constexpr u32 SmmuPdeNext                   = BIT(28);  // points to a page table
        constexpr u32 SmmuPteReadable               = BIT(31);

        // Enough for a 1080p screen
        constexpr size_t MaxScreenPages = 2048;

        /* Offsets of UART-A to UART-D within the UART register page. */
        constexpr uintptr_t UartOffsets[NumUarts] = { 0x000, 0x040, 0x200, 0x300 };
        constexpr u32 UartIrqIds[NumUarts] = { 32 + 36, 32 + 37, 32 + 46, 32 + 90 };
        constexpr Car::Device UartCarDevices[NumUarts] = { Car::uartA, Car::uartB, Car::uartC, Car::uartD };

        /* The UARTs are clocked from PLLP_OUT0 (clock source 0, no divisor), which runs at 408MHz. */
        constexpr u32 UartClockRate = 408000000;

        /* GIC-400 frames are 4KB. GICC and GICV span 2 pages, GICH has a second (per-processor alias) page. */
        constexpr size_t GicdSize = 0x1000ul;
        constexpr size_t GiccSize = 0x2000ul;
        constexpr size_t GichSize = 0x2000ul;
        constexpr size_t GicvSize = 0x2000ul;

        /* The GIC lives in the 2MB region at 0x50000000, itself in the 1GB region at 0x40000000. */
        constexpr uintptr_t MmioRegionPhysicalAddress = 0x40000000ul;
        constexpr uintptr_t GicRegionPhysicalAddress = 0x50000000ul;

        using Stage2L1Builder = cpu::MmuTableBuilder<1, Stage2AddressSpaceSize, true>;
        using Stage2L2Builder = Stage2L1Builder::NextLevelBuilder;
        using Stage2L3Builder = Stage2L2Builder::NextLevelBuilder;

        TEMPORARY alignas(0x1000) u64 g_vttblL1[Stage2L1Builder::tableSize];
        TEMPORARY alignas(0x1000) u64 g_vttblL2Mmio[Stage2L2Builder::tableSize];
        TEMPORARY alignas(0x1000) u64 g_vttblL3Gic[Stage2L3Builder::tableSize];
        TEMPORARY alignas(0x1000) u64 g_vttblL3Sdmmc[Stage2L3Builder::tableSize];
        TEMPORARY alignas(0x1000) u64 g_vttblL3Car[Stage2L3Builder::tableSize];
        TEMPORARY alignas(0x1000) u64 g_vttblL2Reserved[Stage2L2Builder::tableSize];

        /*
            Hot swap development aid: the I2C controllers (I2C1-4: charger, fuel gauge...; I2C5/6: the PMIC, the CPU and
            GPU regulators) and CL-DVFS, in the SD controllers' 2MB block, and the clock and reset controller: read only
            as well, the writes trapped, seen by HotSwap::NoteDeviceWrite and passed on as they were (how long each took
            too: a device whose clock is off stalls the bus). I2C5's reads are trapped too while HotSwap says (see
            SetPmicBusReadsTrapped): what Horizon reads from the PMIC may be ours to say (see FilterPmicBusRead).
        */
        struct WatchedPage {
            uintptr_t physicalAddress;
            uintptr_t va;
        };
        constexpr uintptr_t I2c5PhysicalAddress = 0x7000D000;
        constinit WatchedPage g_watchedPages[] = {
            {0x7000C000, 0},
            {I2c5PhysicalAddress, 0},
            {0x70110000, 0},
            {CarPhysicalAddress, 0},
        };
        constexpr bool WatchDevices = THERMOSPHERE_SD_SELFTEST != 0;

        bool IsI2c5Register(uintptr_t address)
        {
            return (address & ~0xFFul) == I2c5PhysicalAddress;
        }

        bool WriteWatchedPage(uintptr_t address, size_t size, u32 value)
        {
            for (const WatchedPage &page : g_watchedPages) {
                if ((address & ~0xFFFul) != page.physicalAddress || (address & 0xFFF) + size > 0x1000) {
                    continue;
                }
                HotSwap::NoteDeviceWrite(address, size, value);
                if (IsI2c5Register(address)) {
                    HotSwap::NotePmicBusWrite(address & 0xFF, value);
                }
                const uintptr_t va = page.va + (address & 0xFFF);
                const u64 start = THERMOSPHERE_GET_SYSREG(cntpct_el0);
                if (size == 1) {
                    *reinterpret_cast<volatile u8 *>(va) = static_cast<u8>(value);
                } else if (size == 2) {
                    *reinterpret_cast<volatile u16 *>(va) = static_cast<u16>(value);
                } else {
                    *reinterpret_cast<volatile u32 *>(va) = value;
                }
                // Device memory is nGnRE: the write is only known to have arrived once a read of the same device has
                // (its first register: what it holds doesn't matter)
                cpu::dsbSy();
                static_cast<void>(*reinterpret_cast<volatile u32 *>(va & ~0xFFul));
                HotSwap::NoteDeviceWriteDone(address, THERMOSPHERE_GET_SYSREG(cntpct_el0) - start);
                return true;
            }
            return false;
        }

        bool ReadWatchedPage(uintptr_t address, size_t size, u32 *outValue)
        {
            for (const WatchedPage &page : g_watchedPages) {
                if (page.physicalAddress != I2c5PhysicalAddress || (address & ~0xFFFul) != page.physicalAddress ||
                    (address & 0xFFF) + size > 0x1000) {
                    continue;
                }
                const uintptr_t va = page.va + (address & 0xFFF);
                u32 value;
                if (size == 1) {
                    value = *reinterpret_cast<volatile u8 *>(va);
                } else if (size == 2) {
                    value = *reinterpret_cast<volatile u16 *>(va);
                } else {
                    value = *reinterpret_cast<volatile u32 *>(va);
                }
                *outValue = IsI2c5Register(address) ? HotSwap::FilterPmicBusRead(address & 0xFF, value) : value;
                return true;
            }
            return false;
        }

        uintptr_t GetSecondaryGuestRamAddress(u32 id)
        {
            return bootInfo.reservedMemoryAddress + bootInfo.requiredMemorySize + (id - 1) * bootInfo.secondaryGuestMemorySize;
        }

        constinit Uart g_uarts[NumUarts]{};
        constinit Car g_car{};
        constinit Gpio g_gpio{};
        constinit Pinmux g_pinmux{};
        constinit uintptr_t g_displayVa = 0;
        constinit uintptr_t g_timerVa = 0;
        constinit u32 g_screenPages[MaxScreenPages]{}; // physical page numbers
        constinit size_t g_numScreenPages = 0;

        u32 ReadDisplay(u32 reg)
        {
            return *reinterpret_cast<volatile u32 *>(g_displayVa + 4 * reg);
        }

        void WriteDisplay(u32 reg, u32 value)
        {
            *reinterpret_cast<volatile u32 *>(g_displayVa + 4 * reg) = value;
        }

        // Through exosphere's ReadWriteRegister (smc #1), as the kernel does it. Mask 0 reads.
        std::optional<u32> AccessMc(u32 offset, u32 mask = 0, u32 value = 0)
        {
            ExceptionStackFrame frame{};
            frame.x[0] = 0xC3000008;
            frame.x[1] = McPhysicalAddress + offset;
            frame.x[2] = mask;
            frame.x[3] = value;
            traps::CallSmc1(&frame);
            return frame.x[0] == 0 ? std::optional<u32>{static_cast<u32>(frame.x[1])} : std::nullopt;
        }

        // An SMMU table entry: the tables are in the primary guest's RAM
        std::optional<u32> ReadSmmuEntry(uintptr_t pa)
        {
            if (!IsPrimaryGuestRam(pa, 4)) {
                return {};
            }
            const uintptr_t va = MemoryMap::MapGuestPage(pa & ~0xFFFul, 0xFF, 3, 0);
            const u32 entry = *reinterpret_cast<volatile u32 *>(va + (pa & 0xFFC));
            MemoryMap::UnmapGuestPage(0);
            return entry;
        }

        std::optional<uintptr_t> TranslateIova(uintptr_t directory, u32 iova)
        {
            const auto pde = ReadSmmuEntry(directory + (iova >> 22) * 4);
            if (!pde || (*pde & SmmuPdeNext) == 0) {
                return {};
            }
            const auto pte = ReadSmmuEntry((static_cast<uintptr_t>(*pde & SmmuPageNumberMask) << 12) + ((iova >> 12) & 0x3FF) * 4);
            if (!pte || (*pte & SmmuPteReadable) == 0) {
                return {};
            }
            return static_cast<uintptr_t>(*pte & SmmuPageNumberMask) << 12;
        }

        // The page directory the display controller's addresses go through; 0 if they go straight to memory
        std::optional<uintptr_t> GetDisplayPageDirectory()
        {
            const auto config = AccessMc(McSmmuConfig);
            const auto dcAsid = AccessMc(McSmmuDcAsid);
            const auto savedAsid = AccessMc(McSmmuPtbAsid);
            if (!config || !dcAsid || !savedAsid) {
                return {};
            }
            if ((*config & 1) == 0 || (*dcAsid & SmmuAsidEnable) == 0) {
                return 0;
            }

            // The primary guest is paused: nobody else is using PTB_ASID
            AccessMc(McSmmuPtbAsid, 0xFFFFFFFF, *dcAsid & SmmuAsidMask);
            const auto ptb = AccessMc(McSmmuPtbData);
            AccessMc(McSmmuPtbAsid, 0xFFFFFFFF, *savedAsid);
            if (!ptb || (*ptb & SmmuPageNumberMask) == 0) {
                return {};
            }
            return static_cast<uintptr_t>(*ptb & SmmuPageNumberMask) << 12;
        }

    }

    void MapDevices()
    {
        uintptr_t uartBase = MemoryMap::MapPlatformMmio(UartPhysicalAddress, 0x1000);
        for (u32 id = 0; id < NumUarts; id++) {
            g_uarts[id].SetRegisterBase(uartBase + UartOffsets[id]);
        }

        g_car.SetRegisterBase(MemoryMap::MapPlatformMmio(CarPhysicalAddress, 0x1000));
        g_gpio.SetRegisterBase(MemoryMap::MapPlatformMmio(GpioPhysicalAddress, 0x1000));
        g_pinmux.SetRegisterBase(MemoryMap::MapPlatformMmio(PinmuxPhysicalAddress, 0x1000));
        g_displayVa = MemoryMap::MapPlatformMmio(DisplayPhysicalAddress, DisplaySize);
        g_timerVa = MemoryMap::MapPlatformMmio(TimerPhysicalAddress, 0x1000);
        SdCommandProxy::MapRegisters();
        if constexpr (WatchDevices) {
            for (WatchedPage &page : g_watchedPages) {
                page.va = MemoryMap::MapPlatformMmio(page.physicalAddress, 0x1000);
            }
        }
    }

    bool CaptureScreen(Screen &screen)
    {
        // The biggest window showing. The header is the primary guest's: give it back as it was.
        const u32 header = ReadDisplay(DcCmdDisplayWindowHeader);
        u32 bestArea = 0, options = 0, prescaled = 0, depth = 0, stride = 0, kind = 0;
        u64 start = 0;
        for (u32 window = 0; window < NumWindows; window++) {
            WriteDisplay(DcCmdDisplayWindowHeader, BIT(4 + window));
            const u32 windowOptions = ReadDisplay(DcWinWinOptions);
            const u32 windowPrescaled = ReadDisplay(DcWinPrescaledSize);
            const u32 area = (windowPrescaled & 0x7FFF) * (windowPrescaled >> 16 & 0x1FFF);
            if ((windowOptions & WinOptionsEnable) == 0 || area <= bestArea) {
                continue;
            }
            bestArea = area;
            options = windowOptions;
            prescaled = windowPrescaled;
            depth = ReadDisplay(DcWinColorDepth) & 0x7F;
            stride = ReadDisplay(DcWinLineStride) & 0xFFFF;
            kind = ReadDisplay(DcWinbufSurfaceKind);
            start = static_cast<u64>(ReadDisplay(DcWinbufStartAddrHi) & 0x3) << 32 | ReadDisplay(DcWinbufStartAddr);
        }
        WriteDisplay(DcCmdDisplayWindowHeader, header);

        Screen::Format format;
        switch (depth) {
            case ColorDepthB5G6R5:      format = Screen::Format_Rgb565; break;
            case ColorDepthB8G8R8A8:    format = Screen::Format_Bgra8888; break;
            case ColorDepthR8G8B8A8:    format = Screen::Format_Rgba8888; break;
            default:
                return false;
        }
        if ((start & 0xFFF) != 0) {
            return false;
        }

        // The prescaled size is the one going to the panel: rotated, when scanning columns
        screen = {
            .width              = 0,
            .height             = 0,
            .stride             = stride,
            .blockHeightLog2    = kind >> 4 & 7,
            .blockLinear        = (kind & 3) == SurfaceKindBlockLinear,
            .format             = format,
            .size               = 0,
        };
        const u32 lines = prescaled >> 16 & 0x1FFF;
        const u32 pixels = (prescaled & 0x7FFF) / screen.GetBytesPerPixel();
        screen.width = (options & WinOptionsScanColumn) != 0 ? lines : pixels;
        screen.height = (options & WinOptionsScanColumn) != 0 ? pixels : lines;
        if (((kind & 3) != SurfaceKindPitch && !screen.blockLinear) || screen.stride < screen.GetBytesPerPixel() * screen.width) {
            return false;
        }
        if (screen.blockLinear) {
            const u32 linesPerBlock = 8u << screen.blockHeightLog2;
            screen.size = static_cast<size_t>((screen.height + linesPerBlock - 1) / linesPerBlock) * (screen.stride / 64) * (512u << screen.blockHeightLog2);
        } else {
            screen.size = static_cast<size_t>(screen.stride) * screen.height;
        }

        const size_t numPages = (screen.size + 0xFFF) / 0x1000;
        if (screen.stride % 64 != 0 || numPages > MaxScreenPages) {
            return false;
        }

        // Every page has to be the primary guest's: we are about to write there
        const auto directory = GetDisplayPageDirectory();
        if (!directory) {
            return false;
        }
        for (size_t i = 0; i < numPages; i++) {
            const u64 address = start + 0x1000 * i;
            const auto pa = *directory != 0 ? TranslateIova(*directory, static_cast<u32>(address)) : std::optional<uintptr_t>{address};
            if (!pa || !IsPrimaryGuestRam(*pa, 0x1000)) {
                g_numScreenPages = 0;
                return false;
            }
            g_screenPages[i] = static_cast<u32>(*pa >> 12);
        }
        g_numScreenPages = numPages;
        return true;
    }

    std::optional<uintptr_t> GetScreenPage(size_t offset)
    {
        const size_t page = offset / 0x1000;
        return page < g_numScreenPages ? std::optional<uintptr_t>{static_cast<uintptr_t>(g_screenPages[page]) << 12} : std::nullopt;
    }

    Uart &GetUart(u32 id)
    {
        ENSURE(id < NumUarts);
        return g_uarts[id];
    }

    u32 GetUartIrqId(u32 id)
    {
        ENSURE(id < NumUarts);
        return UartIrqIds[id];
    }

    void InitializeUart(u32 id, u32 baudRate, u32 flags)
    {
        ENSURE(id < NumUarts);

        /* UART-B and UART-C TX pins: SFIO for the selected UART, GPIO otherwise. */
        g_gpio.SetMode(Gpio::uart2Tx, id == 1 ? Gpio::Mode::Sfio : Gpio::Mode::Gpio);
        g_gpio.SetMode(Gpio::uart3Tx, id == 2 ? Gpio::Mode::Sfio : Gpio::Mode::Gpio);

        g_pinmux.ConfigureUartPins(id);
        g_car.Reboot(UartCarDevices[id]);

        g_uarts[id].Initialize(baudRate, UartClockRate, (flags & BIT(0)) != 0);
    }

    bool AreSecondaryGuestsPresent()
    {
        // Without an image (only the first secondary guest can have one, for now), there's nothing to run
        const size_t needed = bootInfo.requiredMemorySize + (MAX_GUEST - 1) * bootInfo.secondaryGuestMemorySize;
        return MAX_GUEST == 2 && bootInfo.reservedMemorySize >= needed && bootInfo.guestImageSize != 0;
    }

    bool IsPrimaryGuestRam(uintptr_t address, size_t size)
    {
        // DRAM, up to what's set aside at its top (always, on this platform: see hvisor_boot_info.hpp)
        constexpr uintptr_t dramStart = 0x80000000ul;
        return bootInfo.reservedMemorySize != 0 && address >= dramStart && address <= bootInfo.reservedMemoryAddress &&
            size <= bootInfo.reservedMemoryAddress - address;
    }

    void SetWatchdog(u32 seconds)
    {
        // Timer 8 and watchdog 3, the only pair the secure monitor leaves us (non-secure: see its
        // SetupSecureRegisters); the same from any core
        const uintptr_t timer = g_timerVa + 0x78, watchdog = g_timerVa + 0x160;
        constexpr u32 TimerIndex = 8;
        const auto write = [](uintptr_t address, u32 value) { *reinterpret_cast<volatile u32 *>(address) = value; };
        write(watchdog + 0xC, 0xC45A);          // unlock
        write(watchdog + 0x8, BIT(1));          // disable the counter
        write(timer, 0);
        write(timer + 0x4, BIT(30));            // clear the timer's interrupt
        if (seconds == 0) {
            return;
        }
        write(timer, BIT(31) | BIT(30) | (seconds * 1'000'000u / 4));   // enabled, periodic, microseconds
        write(watchdog, BIT(15) | (1u << 4) | TimerIndex);              // PMC2CAR reset, period 1, that timer
        write(watchdog + 0x8, BIT(0));          // start the counter
    }

    u32 ReadMicrosecondCounter()
    {
        return *reinterpret_cast<volatile u32 *>(g_timerVa + 0x10);   // TIMERUS_CNTR_1US
    }

    bool IsResumeButtonComboHeld()
    {
        // Both volume buttons, which are active low; we only read the pins, they're Horizon's
        return g_gpio.Read(Gpio::volUp) == Gpio::Level::Low && g_gpio.Read(Gpio::volDown) == Gpio::Level::Low;
    }

    bool WritePrimaryGuestDeviceRegister(uintptr_t address, size_t size, u32 value)
    {
        return SdCommandProxy::HandleWrite(address, size, value) || (WatchDevices && WriteWatchedPage(address, size, value));
    }

    bool ReadPrimaryGuestDeviceRegister(uintptr_t address, size_t size, u32 *outValue)
    {
        return WatchDevices && ReadWatchedPage(address, size, outValue);
    }

    void SetPmicBusReadsTrapped(bool trapped)
    {
        if constexpr (WatchDevices) {
            // Its page's stage 2 entry (see ConfigureStage2): no access or read only, the TLBs told
            constexpr uintptr_t sdmmcBlock = SdCommandProxy::RegistersPhysicalAddress & ~(Stage2L2Builder::blockSize - 1);
            static_assert((I2c5PhysicalAddress & ~(Stage2L2Builder::blockSize - 1)) == sdmmcBlock);
            volatile u64 &entry = g_vttblL3Sdmmc[(I2c5PhysicalAddress - sdmmcBlock) / 0x1000];
            entry = (entry & ~static_cast<u64>(cpu::MMU_S2AP_RW)) | (trapped ? cpu::MMU_S2AP_NONE : cpu::MMU_S2AP_RO);
            cpu::dsbSy();
            cpu::TlbInvalidateEl1Stage12();
            cpu::dsbSy();
            cpu::isb();
        }
    }

    u32 ReadMenuButtons()
    {
        constexpr u8 PmicOnOffStatus = 0x15, PowerButtonPressed = BIT(2);
        const auto onOff = ReadPmicRegisterLive(PmicOnOffStatus);
        return (g_gpio.Read(Gpio::volUp) == Gpio::Level::Low ? MenuButton_VolumeUp : 0) |
               (IsVolumeDownHeld() ? MenuButton_VolumeDown : 0) |
               (onOff.has_value() && (*onOff & PowerButtonPressed) != 0 ? MenuButton_Power : 0);
    }

    bool IsVolumeDownHeld()
    {
        return g_gpio.Read(Gpio::volDown) == Gpio::Level::Low;
    }

    void TurnBacklightOff()
    {
        g_gpio.Write(Gpio::lcdBlEn, Gpio::Level::Low);
    }

    GuestConfig GetSecondaryGuestConfig(u32 id)
    {
        ENSURE(id >= 1 && id < MAX_GUEST && AreSecondaryGuestsPresent());
        return GuestConfig{
            .entrypoint = SecondaryGuestRamIpa + RawImageOffset, // until LoadSecondaryGuests
            .argument   = 0,
            .ramIpa     = SecondaryGuestRamIpa,
            .ramPa      = GetSecondaryGuestRamAddress(id),
            .ramSize    = bootInfo.secondaryGuestMemorySize,
            .consoleIpa = UartPhysicalAddress,
        };
    }

    void LoadSecondaryGuests()
    {
        if (!AreSecondaryGuestsPresent() || bootInfo.guestImageSize == 0) {
            return;
        }

        // The boot chain could only give us the image of the first secondary guest, left somewhere in DRAM
        Guest &guest = Guest::Get(1);
        const GuestConfig &config = guest.GetConfig();
        const uintptr_t src = bootInfo.guestImageAddress;

        // Uncached: what the guest will read with its caches on must be in memory
        MemoryMap::MapIdentityBlock(src);
        MemoryMap::MapIdentityBlock(config.ramPa);
        const auto params = LoadGuestImage(reinterpret_cast<const u8 *>(src), bootInfo.guestImageSize, config.ramIpa, config.ramPa, config.ramSize);
        MemoryMap::UnmapIdentityBlock(config.ramPa);
        MemoryMap::UnmapIdentityBlock(src);

        guest.SetBootParameters(params.entrypoint, params.argument);
    }

    uintptr_t ConfigureStage2()
    {
        using namespace cpu;

        constexpr u64 unchangedAttribs = MMU_S2AP_RW | MMU_MEMATTR_UNCHANGED | MMU_INNER_SHAREABLE;
        constexpr u64 deviceAttribs    = MMU_XN | MMU_S2AP_RW | MMU_MEMATTR_DEVICE_NGNRE | MMU_INNER_SHAREABLE;

        if (currentCoreCtx->IsBootCore()) {
            /* Identity-map everything, then punch holes in the GIC. */
            Stage2L1Builder l1{g_vttblL1};
            l1.InitializeTable();
            l1.MapBlockRange(0, 0, BITL(Stage2AddressSpaceSize), unchangedAttribs);

            Stage2L2Builder l2 = l1.MapTable(MmioRegionPhysicalAddress, g_vttblL2Mmio);
            l2.InitializeTable();
            l2.MapBlockRange(MmioRegionPhysicalAddress, MmioRegionPhysicalAddress, Stage2L1Builder::blockSize, unchangedAttribs);

            Stage2L3Builder l3 = l2.MapTable(GicRegionPhysicalAddress, g_vttblL3Gic);
            l3.InitializeTable();
            l3.MapBlockRange(GicRegionPhysicalAddress, GicRegionPhysicalAddress, Stage2L2Builder::blockSize, unchangedAttribs);

            /* GICD -> trapped, GICC -> virtual CPU interface, GICH (both views) and GICV -> access denied. */
            l3.UnmapRange(GicdPhysicalAddress, GicdSize);
            l3.UnmapRange(GichPhysicalAddress, GichSize);
            l3.UnmapRange(GicvPhysicalAddress, GicvSize);
            l3.MapBlockRange(GiccPhysicalAddress, GicvPhysicalAddress, GiccSize, deviceAttribs);

            /* The SD controllers' registers: read only, so that we see what Horizon writes (see SdCommandProxy). */
            {
                constexpr uintptr_t sdmmcBlock = SdCommandProxy::RegistersPhysicalAddress & ~(Stage2L2Builder::blockSize - 1);
                static_assert(sdmmcBlock != (GicRegionPhysicalAddress & ~(Stage2L2Builder::blockSize - 1)));
                Stage2L3Builder l3Sdmmc = l2.MapTable(sdmmcBlock, g_vttblL3Sdmmc);
                l3Sdmmc.InitializeTable();
                l3Sdmmc.MapBlockRange(sdmmcBlock, sdmmcBlock, Stage2L2Builder::blockSize, unchangedAttribs);
                l3Sdmmc.UnmapRange(SdCommandProxy::RegistersPhysicalAddress, SdCommandProxy::RegistersSize);
                l3Sdmmc.MapBlockRange(
                    SdCommandProxy::RegistersPhysicalAddress, SdCommandProxy::RegistersPhysicalAddress,
                    SdCommandProxy::RegistersSize, MMU_S2AP_RO | MMU_MEMATTR_UNCHANGED | MMU_INNER_SHAREABLE
                );
                if constexpr (WatchDevices) {
                    for (const WatchedPage &page : g_watchedPages) {
                        if ((page.physicalAddress & ~(Stage2L2Builder::blockSize - 1)) != sdmmcBlock) {
                            continue;
                        }
                        l3Sdmmc.UnmapRange(page.physicalAddress, 0x1000);
                        l3Sdmmc.MapBlockRange(
                            page.physicalAddress, page.physicalAddress, 0x1000,
                            MMU_S2AP_RO | MMU_MEMATTR_UNCHANGED | MMU_INNER_SHAREABLE
                        );
                    }
                }
            }
            if constexpr (WatchDevices) {
                constexpr uintptr_t carBlock = CarPhysicalAddress & ~(Stage2L2Builder::blockSize - 1);
                static_assert(carBlock != (GicRegionPhysicalAddress & ~(Stage2L2Builder::blockSize - 1)));
                static_assert(carBlock != (SdCommandProxy::RegistersPhysicalAddress & ~(Stage2L2Builder::blockSize - 1)));
                Stage2L3Builder l3Car = l2.MapTable(carBlock, g_vttblL3Car);
                l3Car.InitializeTable();
                l3Car.MapBlockRange(carBlock, carBlock, Stage2L2Builder::blockSize, unchangedAttribs);
                l3Car.UnmapRange(CarPhysicalAddress, 0x1000);
                l3Car.MapBlockRange(
                    CarPhysicalAddress, CarPhysicalAddress, 0x1000, MMU_S2AP_RO | MMU_MEMATTR_UNCHANGED | MMU_INNER_SHAREABLE
                );
            }

            /* What was set aside for us and the secondary guests isn't the primary guest's. */
            if (bootInfo.reservedMemorySize != 0) {
                const uintptr_t start = bootInfo.reservedMemoryAddress;
                const size_t size = bootInfo.reservedMemorySize;
                const uintptr_t block = start & ~(Stage2L1Builder::blockSize - 1);
                ENSURE(((start | size) & (Stage2L2Builder::blockSize - 1)) == 0);
                ENSURE(block == ((start + size - 1) & ~(Stage2L1Builder::blockSize - 1)) && block != MmioRegionPhysicalAddress);

                Stage2L2Builder l2Reserved = l1.MapTable(block, g_vttblL2Reserved);
                l2Reserved.InitializeTable();
                l2Reserved.MapBlockRange(block, block, Stage2L1Builder::blockSize, unchangedAttribs);
                l2Reserved.UnmapRange(start, size);
            }
        }

        return Va2Pa(g_vttblL1);
    }

    u64 *GetPrimaryStage2Table(uintptr_t pa)
    {
        for (u64 *table : {g_vttblL1, g_vttblL2Mmio, g_vttblL3Gic, g_vttblL3Sdmmc, g_vttblL3Car, g_vttblL2Reserved}) {
            if (cpu::Va2Pa(table) == pa) {
                return table;
            }
        }
        return nullptr;
    }

}
