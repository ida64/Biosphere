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

#include "hvisor_sd_card.hpp"

#if defined(PLATFORM_TEGRA_T210_NINTENDO)

#include <vapours.hpp>

#include "hvisor_sd_card_glue.hpp"
#include <cstdio>
#include <sdmmc/impl/sdmmc_timer.hpp>
#include "hvisor_sd_command_proxy.hpp"
#include "hvisor_tegra_display_registers.hpp"
#include "hvisor_platform_tegra.hpp"
#include "../../hvisor_boot_info.hpp"
#include "../../hvisor_core_context.hpp"
#include "../../hvisor_hot_swap.hpp"
#include "../../hvisor_memory_map.hpp"
#include "../../cpu/hvisor_cpu_instructions.hpp"
#include "../../cpu/hvisor_cpu_sysreg_general.hpp"
#include "../../hvisor_guest_pause.hpp"
#include "../../cpu/hvisor_cpu_caches.hpp"

/*
    What Horizon expects to find on wake, from its driver's sleep/wake paths (SdCardDeviceAccessor::PutSdCardToSleep
    and AwakenSdCard, SdmmcController::PutToSleep and Awaken, in libvapours' sdmmc, which mirrors Nintendo's):

    - Before deep sleep, Horizon only stops the clock to the card, turns the host's bus power off and holds the
      controller in reset. The card itself keeps its power (POW_SD_EN high, LDO2 on), its RCA, its bus width and
      speed mode, and stays selected (transfer state).
    - On wake, Horizon brings the controller out of reset and back to the bus power, width, speed mode and tap value
      it saved, then sends CMD13 (SEND_STATUS) with the RCA it saved. Nothing else: no CMD0, no new initialization.
      If CMD13 fails, it forces card detection, which reports the card as removed then inserted: fs then considers
      the SD card was pulled out.

    FinalState::Selected is for such a Horizon: the card powered, selected, at 1.8V signalling, 4-bit, in the speed
    mode the driver picked (the same choice as Horizon's driver makes: SDR104 first, then fallbacks), put to sleep
    with the very same code (sdmmc::PutSdCardToSleep): controller in reset, its clock off. The RCA is the card's
    choice (CMD3), and may not be the one Horizon knows: SdCommandProxy translates.

    FinalState::PoweredOff is for a Horizon whose driver deactivates the card before deep sleep (and activates it
    again on wake): the card is shut down with the very same code (sdmmc::Deactivate), which leaves the controller
    in reset with its clock off, LDO2 off, POW_SD_EN low, the SDMMC1 I/O rail off and the pads in 3.3V mode.

    So the card's power (LDO2, POW_SD_EN, the PMC's SDMMC1 I/O rail and voltage) is whatever the final state says.
    Everything else this file and the driver touch is put back as it was found in Initialize: PLLC4 and the SDMMC
    legacy TM clock (the driver configures them, deep sleep turns them off), the SDMMC1 clock source, I2C5 (the
    PMIC's bus, which the warmboot firmware leaves in reset with its clock off), the SDMMC1 pins' pinmux, pad
    configuration and GPIO configuration.
*/

namespace ams::sdmmc::impl::i2c_impl {

    // Defined in libvapours' sdmmc_io_impl.board.nintendo_nx.cpp, which declares them in no header
    enum Port {
        Port_1 = 0,
        Port_5 = 4,

        Port_Count = 5,
    };

    void SetRegisterAddress(Port port, uintptr_t address);
    void Initialize(Port port);
    bool Query(void *dst, size_t dst_size, Port port, int address, int r);
    bool Send(Port port, int address, int r, const void *src, size_t src_size);

}

namespace ams::hvisor::platform {

    namespace {

        constexpr auto Port = sdmmc::Port_SdCard0;

        constexpr uintptr_t DramStart = 0x80000000ul;

        // The 1GB blocks identity-mapped at EL2 use the first entries of the translation table as L1 entries, and
        // only the first 16 are free for that (see MemoryMap): physical addresses below 16GB, all of DRAM.
        constexpr uintptr_t IdentityMapLimit = 16ul << 30;
        constexpr u32 IdentityBlockShift = 30;

        // At the start of the DMA window: the driver's work buffer (64 bytes; DMA reads SCR, SSR, switch status there)
        constexpr size_t WorkBufferAreaSize = 0x1000;

        constexpr uintptr_t CarPhysicalAddress      = 0x60006000ul;
        constexpr uintptr_t GpioPhysicalAddress     = 0x6000D000ul;
        constexpr uintptr_t ApbMiscPhysicalAddress  = 0x70000000ul;
        constexpr uintptr_t PmcPhysicalAddress      = 0x7000E400ul;
        constexpr uintptr_t McPhysicalAddress       = 0x70019000ul;

        // CAR: SDMMC1 is bit 14 of the L registers, I2C5 bit 15 of the H registers, the SDMMC legacy TM clock bit 1 of Y
        constexpr u32 CarSdmmc1Bit      = BIT(14);
        constexpr u32 CarI2c5Bit        = BIT(15);
        constexpr u32 CarLegacyTmBit    = BIT(1);
        constexpr u32 ClkSourceClkM     = 6u << 29; // 19.2MHz, which the driver's I2C divisor assumes

        constexpr u32 Pllc4Enable       = reg::EncodeMask(CLK_RST_REG_BITS_MASK(PLLC4_BASE_PLLC4_ENABLE));

        // GPIO: each controller has 4 ports, its registers 0x100 apart; each register type 0x10 apart, a word per
        // port. Writing to a register + 0x80 only changes the bits set in bits 8-15 (masked write).
        // POW_SD_EN is GPIO E4; GPIO M0-M5 are the SDMMC1 pins (CLK, CMD, DAT0-3).
        constexpr uintptr_t GpioCnf = 0x00, GpioOe = 0x10, GpioOut = 0x20, GpioMaskedWrite = 0x80;
        constexpr uintptr_t GpioPortE = 0x100 * (4 / 4) + 4 * (4 % 4);
        constexpr uintptr_t GpioPortM = 0x100 * (12 / 4) + 4 * (12 % 4);
        constexpr u32 Sdmmc1PinBits = 0x3F;

        constexpr uintptr_t PinmuxRegisters[] = {
            PINMUX_AUX_SDMMC1_CLK, PINMUX_AUX_SDMMC1_CMD, PINMUX_AUX_SDMMC1_DAT3, PINMUX_AUX_SDMMC1_DAT2,
            PINMUX_AUX_SDMMC1_DAT1, PINMUX_AUX_SDMMC1_DAT0, PINMUX_AUX_DMIC3_CLK,
        };

        // What Initialize finds, and Finalize puts back
        struct HardwareState {
            u32 carRstDevicesL, carClkOutEnbL, carClkSourceSdmmc1;
            u32 carRstDevicesH, carClkOutEnbH, carClkSourceI2c5;
            u32 carClkOutEnbY, carClkSourceLegacyTm;
            u32 carPllc4Base;
            u32 pinmux[std::size(PinmuxRegisters)];
            u32 sdmmc1PadCfg;
            u32 gpioE[3], gpioM[3]; // CNF, OE, OUT
            u32 pmcNoIoPower, pmcPwrDetVal;
        };

        struct Session {
            bool active;
            bool cardActive;
            u32 sectorCount;
            sdmmc::SpeedMode speedMode;
            sdmmc::BusWidth busWidth;
            u16 rca;
            u16 identityBlocks; // which 1GB blocks we identity-mapped
            uintptr_t dmaWindow;
            HardwareState saved;
        };

        constinit Session g_session{};

        uintptr_t Car()     { return dd::QueryIoMapping(CarPhysicalAddress, 0x1000); }
        uintptr_t Gpio()    { return dd::QueryIoMapping(GpioPhysicalAddress, 0x1000); }
        uintptr_t ApbMisc() { return dd::QueryIoMapping(ApbMiscPhysicalAddress, 0x4000); }

        u32 ReadPmc(u32 offset)
        {
            const auto value = sd_card_glue::AccessSecureRegister(PmcPhysicalAddress + offset);
            ENSURE(value.has_value());
            return *value;
        }

        uintptr_t GetDmaWindow()
        {
            const size_t size = bootInfo.dmaWindowSize;
            if (size < WorkBufferAreaSize || bootInfo.reservedMemorySize < size) {
                return 0;
            }
            return bootInfo.reservedMemoryAddress + bootInfo.reservedMemorySize - size;
        }

        // Uncacheable (the driver's buffers), or normal write-back (callers then do the cache maintenance)
        void MapIdentity(uintptr_t pa, size_t size, bool cacheable = false)
        {
            volatile u64 *table = reinterpret_cast<volatile u64 *>(MemoryMap::ttblVa);
            for (uintptr_t block = pa >> IdentityBlockShift; block <= (pa + size - 1) >> IdentityBlockShift; block++) {
                // Already mapped, by us or by someone else (the screen log's framebuffer block, uncacheable as well)
                if ((g_session.identityBlocks & BIT(block)) != 0 || (table[block] & 1) != 0) {
                    continue;
                }
                MemoryMap::MapIdentityBlock(block << IdentityBlockShift, cacheable);
                g_session.identityBlocks |= BIT(block);
            }
        }

        void UnmapIdentity()
        {
            for (u32 block = 0; block < IdentityMapLimit >> IdentityBlockShift; block++) {
                if ((g_session.identityBlocks & BIT(block)) != 0) {
                    MemoryMap::UnmapIdentityBlock(static_cast<uintptr_t>(block) << IdentityBlockShift);
                }
            }
            g_session.identityBlocks = 0;
        }

        // Buffers: DRAM, devices allowed (not what's protected for us), in what we can identity-map
        void CheckBuffer(uintptr_t pa, size_t size)
        {
            ENSURE2(
                pa >= DramStart && size != 0 && size <= IdentityMapLimit - pa && (pa & 7) == 0,
                "bad SD card buffer 0x%lx (0x%lx bytes)\n", pa, size
            );
            if (bootInfo.reservedMemorySize != 0) {
                const uintptr_t protectedStart = bootInfo.reservedMemoryAddress;
                const uintptr_t protectedEnd = g_session.dmaWindow;
                ENSURE2(pa + size <= protectedStart || pa >= protectedEnd, "SD card buffer 0x%lx in protected memory\n", pa);
            }
        }

        void SaveHardwareState(HardwareState &s)
        {
            const uintptr_t car = Car(), gpio = Gpio(), apb = ApbMisc();
            s.carRstDevicesL        = reg::Read(car + CLK_RST_CONTROLLER_RST_DEVICES_L);
            s.carClkOutEnbL         = reg::Read(car + CLK_RST_CONTROLLER_CLK_OUT_ENB_L);
            s.carClkSourceSdmmc1    = reg::Read(car + CLK_RST_CONTROLLER_CLK_SOURCE_SDMMC1);
            s.carRstDevicesH        = reg::Read(car + CLK_RST_CONTROLLER_RST_DEVICES_H);
            s.carClkOutEnbH         = reg::Read(car + CLK_RST_CONTROLLER_CLK_OUT_ENB_H);
            s.carClkSourceI2c5      = reg::Read(car + CLK_RST_CONTROLLER_CLK_SOURCE_I2C5);
            s.carClkOutEnbY         = reg::Read(car + CLK_RST_CONTROLLER_CLK_OUT_ENB_Y);
            s.carClkSourceLegacyTm  = reg::Read(car + CLK_RST_CONTROLLER_CLK_SOURCE_SDMMC_LEGACY_TM);
            s.carPllc4Base          = reg::Read(car + CLK_RST_CONTROLLER_PLLC4_BASE);
            for (size_t i = 0; i < std::size(PinmuxRegisters); i++) {
                s.pinmux[i] = reg::Read(apb + PinmuxRegisters[i]);
            }
            s.sdmmc1PadCfg = reg::Read(apb + APB_MISC_GP_SDMMC1_PAD_CFGPADCTRL);
            constexpr uintptr_t gpioRegs[3] = { GpioCnf, GpioOe, GpioOut };
            for (size_t i = 0; i < 3; i++) {
                s.gpioE[i] = reg::Read(gpio + GpioPortE + gpioRegs[i]);
                s.gpioM[i] = reg::Read(gpio + GpioPortM + gpioRegs[i]);
            }
            s.pmcNoIoPower = ReadPmc(APBDEV_PMC_NO_IOPOWER);
            s.pmcPwrDetVal = ReadPmc(APBDEV_PMC_PWR_DET_VAL);
        }

        void RestoreGpioBits(uintptr_t reg, u32 mask, u32 value)
        {
            reg::Write(Gpio() + reg + GpioMaskedWrite, (mask << 8) | (value & mask));
        }

        void SetCarBit(u32 setOffset, u32 clrOffset, u32 bit, bool set)
        {
            reg::Write(Car() + (set ? setOffset : clrOffset), bit);
        }

        void RestoreHardwareState(const HardwareState &s)
        {
            const uintptr_t car = Car(), apb = ApbMisc();

            // SDMMC1 stays in reset with its clock off, as deep sleep leaves it: Horizon's wake path releases it itself.
            reg::Write(car + CLK_RST_CONTROLLER_RST_DEV_L_SET, CarSdmmc1Bit);
            reg::Write(car + CLK_RST_CONTROLLER_CLK_ENB_L_CLR, CarSdmmc1Bit);
            reg::Write(car + CLK_RST_CONTROLLER_CLK_SOURCE_SDMMC1, s.carClkSourceSdmmc1);

            // The legacy TM clock, then PLLC4, which only SDMMC1 used (stopped before its source)
            reg::Write(car + CLK_RST_CONTROLLER_CLK_SOURCE_SDMMC_LEGACY_TM, s.carClkSourceLegacyTm);
            SetCarBit(CLK_RST_CONTROLLER_CLK_ENB_Y_SET, CLK_RST_CONTROLLER_CLK_ENB_Y_CLR, CarLegacyTmBit, (s.carClkOutEnbY & CarLegacyTmBit) != 0);
            if (reg::Read(car + CLK_RST_CONTROLLER_PLLC4_BASE) != s.carPllc4Base) {
                reg::ReadWrite(car + CLK_RST_CONTROLLER_PLLC4_BASE, 0, Pllc4Enable);
                reg::Write(car + CLK_RST_CONTROLLER_PLLC4_BASE, s.carPllc4Base & ~Pllc4Enable);
                reg::Write(car + CLK_RST_CONTROLLER_PLLC4_BASE, s.carPllc4Base);
            }

            // Pins: pinmux and pad configuration, then the GPIO controller's view of them (only our bits)
            for (size_t i = 0; i < std::size(PinmuxRegisters); i++) {
                reg::Write(apb + PinmuxRegisters[i], s.pinmux[i]);
            }
            reg::Write(apb + APB_MISC_GP_SDMMC1_PAD_CFGPADCTRL, s.sdmmc1PadCfg);
            constexpr uintptr_t gpioRegs[3] = { GpioCnf, GpioOe, GpioOut };
            for (size_t i = 0; i < 3; i++) {
                RestoreGpioBits(GpioPortM + gpioRegs[i], Sdmmc1PinBits, s.gpioM[i]);
            }
            reg::Read(Gpio() + GpioPortM + GpioOut);

            // I2C5 last: the driver talks to the PMIC over it until the card is put to sleep or powered off. Untouched
            // (the card woken up as Horizon left it): left alone, the secure monitor may still use it on its way to sleep.
            const bool i2c5Untouched =
                (reg::Read(car + CLK_RST_CONTROLLER_RST_DEVICES_H) & CarI2c5Bit) == (s.carRstDevicesH & CarI2c5Bit) &&
                (reg::Read(car + CLK_RST_CONTROLLER_CLK_OUT_ENB_H) & CarI2c5Bit) == (s.carClkOutEnbH & CarI2c5Bit) &&
                reg::Read(car + CLK_RST_CONTROLLER_CLK_SOURCE_I2C5) == s.carClkSourceI2c5;
            if (i2c5Untouched) {
                return;
            }
            SetCarBit(CLK_RST_CONTROLLER_RST_DEV_H_SET, CLK_RST_CONTROLLER_RST_DEV_H_CLR, CarI2c5Bit, true);
            reg::Write(car + CLK_RST_CONTROLLER_CLK_SOURCE_I2C5, s.carClkSourceI2c5);
            SetCarBit(CLK_RST_CONTROLLER_CLK_ENB_H_SET, CLK_RST_CONTROLLER_CLK_ENB_H_CLR, CarI2c5Bit, (s.carClkOutEnbH & CarI2c5Bit) != 0);
            SetCarBit(CLK_RST_CONTROLLER_RST_DEV_H_SET, CLK_RST_CONTROLLER_RST_DEV_H_CLR, CarI2c5Bit, (s.carRstDevicesH & CarI2c5Bit) != 0);
            reg::Read(car + CLK_RST_CONTROLLER_RST_DEVICES_H);
        }

        // As libexosphere's clkrst::EnableI2c5Clock: the warmboot firmware leaves I2C5 in reset, its clock off
        void EnableI2c5()
        {
            const uintptr_t car = Car();
            reg::Write(car + CLK_RST_CONTROLLER_RST_DEV_H_SET, CarI2c5Bit);
            reg::Write(car + CLK_RST_CONTROLLER_CLK_ENB_H_CLR, CarI2c5Bit);
            reg::Write(car + CLK_RST_CONTROLLER_CLK_SOURCE_I2C5, ClkSourceClkM);
            reg::Write(car + CLK_RST_CONTROLLER_CLK_ENB_H_SET, CarI2c5Bit);
            reg::Read(car + CLK_RST_CONTROLLER_CLK_OUT_ENB_H);
            util::WaitMicroSeconds(5);
            reg::Write(car + CLK_RST_CONTROLLER_RST_DEV_H_CLR, CarI2c5Bit);
            reg::Read(car + CLK_RST_CONTROLLER_RST_DEVICES_H);
        }

        // As fusee does it: normally, Horizon's boot sysmodule sets these up when it configures all the pins
        void ConfigureInitialPinmux()
        {
            const uintptr_t apb = ApbMisc();
            reg::ReadWrite(apb + PINMUX_AUX_SDMMC1_CLK,  PINMUX_REG_BITS_ENUM(AUX_E_INPUT,             ENABLE),
                                                         PINMUX_REG_BITS_ENUM(AUX_TRISTATE,       PASSTHROUGH),
                                                         PINMUX_REG_BITS_ENUM(AUX_PUPD,             PULL_DOWN),
                                                         PINMUX_REG_BITS_ENUM(AUX_SDMMC1_CLK_PM,       SDMMC1));

            reg::ReadWrite(apb + PINMUX_AUX_SDMMC1_CMD,  PINMUX_REG_BITS_ENUM(AUX_E_INPUT,             ENABLE),
                                                         PINMUX_REG_BITS_ENUM(AUX_TRISTATE,       PASSTHROUGH),
                                                         PINMUX_REG_BITS_ENUM(AUX_PUPD,               PULL_UP),
                                                         PINMUX_REG_BITS_ENUM(AUX_SDMMC1_CMD_PM,       SDMMC1));

            reg::ReadWrite(apb + PINMUX_AUX_SDMMC1_DAT3, PINMUX_REG_BITS_ENUM(AUX_E_INPUT,             ENABLE),
                                                         PINMUX_REG_BITS_ENUM(AUX_TRISTATE,       PASSTHROUGH),
                                                         PINMUX_REG_BITS_ENUM(AUX_PUPD,               PULL_UP),
                                                         PINMUX_REG_BITS_ENUM(AUX_SDMMC1_DAT3_PM,      SDMMC1));

            reg::ReadWrite(apb + PINMUX_AUX_SDMMC1_DAT2, PINMUX_REG_BITS_ENUM(AUX_E_INPUT,             ENABLE),
                                                         PINMUX_REG_BITS_ENUM(AUX_TRISTATE,       PASSTHROUGH),
                                                         PINMUX_REG_BITS_ENUM(AUX_PUPD,               PULL_UP),
                                                         PINMUX_REG_BITS_ENUM(AUX_SDMMC1_DAT2_PM,      SDMMC1));

            reg::ReadWrite(apb + PINMUX_AUX_SDMMC1_DAT1, PINMUX_REG_BITS_ENUM(AUX_E_INPUT,             ENABLE),
                                                         PINMUX_REG_BITS_ENUM(AUX_TRISTATE,       PASSTHROUGH),
                                                         PINMUX_REG_BITS_ENUM(AUX_PUPD,               PULL_UP),
                                                         PINMUX_REG_BITS_ENUM(AUX_SDMMC1_DAT1_PM,      SDMMC1));

            reg::ReadWrite(apb + PINMUX_AUX_SDMMC1_DAT0, PINMUX_REG_BITS_ENUM(AUX_E_INPUT,             ENABLE),
                                                         PINMUX_REG_BITS_ENUM(AUX_TRISTATE,       PASSTHROUGH),
                                                         PINMUX_REG_BITS_ENUM(AUX_PUPD,               PULL_UP),
                                                         PINMUX_REG_BITS_ENUM(AUX_SDMMC1_DAT0_PM,      SDMMC1));

            reg::ReadWrite(apb + PINMUX_AUX_DMIC3_CLK,   PINMUX_REG_BITS_ENUM(AUX_E_OD,               DISABLE),
                                                         PINMUX_REG_BITS_ENUM(AUX_E_INPUT,            DISABLE),
                                                         PINMUX_REG_BITS_ENUM(AUX_TRISTATE,       PASSTHROUGH),
                                                         PINMUX_REG_BITS_ENUM(AUX_SDMMC1_DAT0_PM,       RSVD2));
        }

        // The generic timer, which all the driver's waits and timeouts count on, against the SoC's microsecond
        // counter (TIMERUS): 10ms of the latter, given up after 100ms of the former
        void LogTimerCheck()
        {
            constexpr uintptr_t TimerusCounterPhysicalAddress = 0x60005010ul; // TIMERUS_CNTR_1US
            const uintptr_t timerus = dd::QueryIoMapping(TimerusCounterPhysicalAddress, sizeof(u32));
            const u64 frequency = THERMOSPHERE_GET_SYSREG(cntfrq_el0);
            const auto genericTicks = [] { cpu::isb(); return THERMOSPHERE_GET_SYSREG(cntpct_el0); };

            const u32 us0 = reg::Read(timerus);
            const u64 ticks0 = genericTicks();
            while (reg::Read(timerus) - us0 < 10'000 && (genericTicks() - ticks0) * 1'000'000ul / frequency < 100'000) {
            }
            const u32 us = reg::Read(timerus) - us0;
            const u64 ticks = genericTicks() - ticks0;
            DEBUG(
                "EL2: SD timer check: cntfrq %lu Hz, %u us of TIMERUS = %lu ticks = %lu us of the generic timer\n",
                frequency, us, ticks, ticks * 1'000'000ul / frequency
            );
        }

        /*
            Horizon's pinmux driver (bus) saves every pin and pad control register and puts them in a sleep
            configuration on its way to sleep, and writes the saved values back on wake (before FS wakes the SD card):
            pinmux and pad control registers keep their values across deep sleep. So on wake, every pin is in Horizon's
            sleep configuration; the GPIO driver does the same with its pads. Taken on coldboot (the state the driver
            works in, fusee's), compared on wake: what differs is logged.
        */
        constexpr uintptr_t PinmuxStart     = 0x3000, PinmuxEnd = 0x32C8;   // PINMUX_AUX_*
        constexpr uintptr_t PadCtrlStart    = 0x8D0, PadCtrlEnd = 0xB70;    // APB_MISC_GP_* pad controls
        constexpr size_t NumGpioControllers = 8;                            // 0x100 apart, 4 ports each
        constexpr uintptr_t GpioRegistersPerController = 0x30 / sizeof(u32); // CNF, OE, OUT, for 4 ports

        struct PinState {
            u32 pinmux[(PinmuxEnd - PinmuxStart) / sizeof(u32)];
            u32 padCtrl[(PadCtrlEnd - PadCtrlStart) / sizeof(u32)];
            u32 gpio[NumGpioControllers * GpioRegistersPerController];
        };

        // Survives deep sleep (.bss is only cleared on coldboot); the other one is only too big for the stack
        PinState g_coldbootPinState;
        PinState g_wakePinState;
        bool g_coldbootPinStateValid;

        void ReadPinState(PinState &state)
        {
            const uintptr_t apb = ApbMisc(), gpio = Gpio();
            for (size_t i = 0; i < std::size(state.pinmux); i++) {
                state.pinmux[i] = reg::Read(apb + PinmuxStart + i * sizeof(u32));
            }
            for (size_t i = 0; i < std::size(state.padCtrl); i++) {
                state.padCtrl[i] = reg::Read(apb + PadCtrlStart + i * sizeof(u32));
            }
            for (size_t i = 0; i < std::size(state.gpio); i++) {
                const size_t controller = i / GpioRegistersPerController, index = i % GpioRegistersPerController;
                state.gpio[i] = reg::Read(gpio + 0x100 * controller + index * sizeof(u32));
            }
        }

        // Returns how many registers it changed
        size_t WritePinState(const PinState &state)
        {
            const uintptr_t apb = ApbMisc(), gpio = Gpio();
            size_t changed = 0;
            const auto write = [&changed](uintptr_t address, u32 value) {
                if (reg::Read(address) != value) {
                    reg::Write(address, value);
                    changed++;
                }
            };
            for (size_t i = 0; i < std::size(state.pinmux); i++) {
                write(apb + PinmuxStart + i * sizeof(u32), state.pinmux[i]);
            }
            for (size_t i = 0; i < std::size(state.padCtrl); i++) {
                write(apb + PadCtrlStart + i * sizeof(u32), state.padCtrl[i]);
            }
            for (size_t i = 0; i < std::size(state.gpio); i++) {
                const size_t controller = i / GpioRegistersPerController, index = i % GpioRegistersPerController;
                write(gpio + 0x100 * controller + index * sizeof(u32), state.gpio[i]);
            }
            reg::Read(gpio);
            return changed;
        }

        void LogPinStateDiff()
        {
            if (CoreContext::IsColdboot()) {
                ReadPinState(g_coldbootPinState);
                g_coldbootPinStateValid = true;
                return;
            }
            if (!g_coldbootPinStateValid) {
                return;
            }

            PinState &now = g_wakePinState;
            ReadPinState(now);
            size_t differences = 0;
            for (size_t i = 0; i < std::size(now.pinmux); i++) {
                if (now.pinmux[i] != g_coldbootPinState.pinmux[i]) {
                    DEBUG("EL2: SD pins: pinmux 0x%04lx: coldboot 0x%x, now 0x%x\n", PinmuxStart + i * sizeof(u32), g_coldbootPinState.pinmux[i], now.pinmux[i]);
                    differences++;
                }
            }
            for (size_t i = 0; i < std::size(now.padCtrl); i++) {
                if (now.padCtrl[i] != g_coldbootPinState.padCtrl[i]) {
                    DEBUG("EL2: SD pins: pad ctrl 0x%04lx: coldboot 0x%x, now 0x%x\n", PadCtrlStart + i * sizeof(u32), g_coldbootPinState.padCtrl[i], now.padCtrl[i]);
                    differences++;
                }
            }
            for (size_t i = 0; i < std::size(now.gpio); i++) {
                if (now.gpio[i] != g_coldbootPinState.gpio[i]) {
                    const size_t controller = i / GpioRegistersPerController, index = i % GpioRegistersPerController;
                    DEBUG(
                        "EL2: SD pins: GPIO %s port %c: coldboot 0x%x, now 0x%x\n", index < 4 ? "CNF" : index < 8 ? "OE" : "OUT",
                        static_cast<char>('A' + controller * 4 + index % 4), g_coldbootPinState.gpio[i], now.gpio[i]
                    );
                    differences++;
                }
            }
            DEBUG("EL2: SD pins: %lu registers differ from coldboot\n", differences);
        }

        // The SDMMC1 pins as on coldboot, where the driver works (the boot chain's, then ConfigureInitialPinmux, as
        // Initialize does), with GPIO M0-M5 given to the controller (SFIO), as the driver has them while the card is
        // powered. Horizon's pinmux driver parks and tristates them on its way to deep sleep.
        [[maybe_unused]] bool ApplyColdbootPins()
        {
            if (!g_coldbootPinStateValid) {
                return false;
            }
            const uintptr_t apb = ApbMisc();
            for (const uintptr_t pinmux : PinmuxRegisters) {
                reg::Write(apb + pinmux, g_coldbootPinState.pinmux[(pinmux - PinmuxStart) / sizeof(u32)]);
            }
            static_assert(APB_MISC_GP_SDMMC1_PAD_CFGPADCTRL >= PadCtrlStart && APB_MISC_GP_SDMMC1_PAD_CFGPADCTRL < PadCtrlEnd);
            reg::Write(apb + APB_MISC_GP_SDMMC1_PAD_CFGPADCTRL, g_coldbootPinState.padCtrl[(APB_MISC_GP_SDMMC1_PAD_CFGPADCTRL - PadCtrlStart) / sizeof(u32)]);
            RestoreGpioBits(GpioPortM + GpioCnf, Sdmmc1PinBits, 0);
            reg::Read(Gpio() + GpioPortM + GpioCnf);
            ConfigureInitialPinmux();
            return true;
        }

        // The PMIC's registers (MAX77620 at 0x3C on I2C5: regulators, FPS, its GPIOs), taken right after the driver's
        // power-off on coldboot, compared at the same point on wake (the PMIC keeps its state across deep sleep)
        constexpr u8 Max77620Address = 0x3C;
        constexpr size_t PmicRegisterCount = 0x60;
        u8 g_coldbootPmic[PmicRegisterCount];
        bool g_coldbootPmicValid;

        // The CPU's and the GPU's regulators (MAX77621 at 0x1B and 0x1C on I2C5: VOUT, VOUT_DVS, CONTROL1/2, chip ID),
        // likewise
        constexpr u8 Max77621Addresses[] = {0x1B, 0x1C};
        constexpr size_t Max77621RegisterCount = 6;
        u8 g_coldbootMax77621[std::size(Max77621Addresses)][Max77621RegisterCount];
        bool g_coldbootMax77621Valid[std::size(Max77621Addresses)];

        void LogMax77621Diff()
        {
            for (size_t d = 0; d < std::size(Max77621Addresses); d++) {
                u8 now[Max77621RegisterCount];
                bool read = true;
                for (size_t i = 0; i < Max77621RegisterCount; i++) {
                    read = read && sdmmc::impl::i2c_impl::Query(&now[i], 1, sdmmc::impl::i2c_impl::Port_5, Max77621Addresses[d], static_cast<int>(i));
                }
                if (!read) {
                    DEBUG("EL2: SD MAX77621 0x%x: unread\n", Max77621Addresses[d]);
                    continue;
                }
                DEBUG(
                    "EL2: SD MAX77621 0x%x: %02x %02x %02x %02x %02x %02x\n", Max77621Addresses[d],
                    now[0], now[1], now[2], now[3], now[4], now[5]
                );
                if (CoreContext::IsColdboot()) {
                    std::memcpy(g_coldbootMax77621[d], now, sizeof(now));
                    g_coldbootMax77621Valid[d] = true;
                } else if (g_coldbootMax77621Valid[d] && std::memcmp(g_coldbootMax77621[d], now, sizeof(now)) != 0) {
                    const u8 *c = g_coldbootMax77621[d];
                    DEBUG(
                        "EL2: SD MAX77621 0x%x differs, coldboot: %02x %02x %02x %02x %02x %02x\n", Max77621Addresses[d],
                        c[0], c[1], c[2], c[3], c[4], c[5]
                    );
                }
            }
        }

        void LogPmicDiff()
        {
            u8 now[PmicRegisterCount];
            size_t failures = 0;
            for (size_t i = 0; i < PmicRegisterCount; i++) {
                if (!sdmmc::impl::i2c_impl::Query(&now[i], 1, sdmmc::impl::i2c_impl::Port_5, Max77620Address, static_cast<int>(i))) {
                    now[i] = 0;
                    failures++;
                }
            }
            if (failures != 0) {
                DEBUG("EL2: SD PMIC: %lu register reads failed\n", failures);
            }

            if (CoreContext::IsColdboot()) {
                std::memcpy(g_coldbootPmic, now, sizeof(now));
                g_coldbootPmicValid = true;
                return;
            }
            if (!g_coldbootPmicValid) {
                return;
            }

            size_t differences = 0;
            for (size_t i = 0; i < PmicRegisterCount; i++) {
                if (now[i] != g_coldbootPmic[i]) {
                    DEBUG("EL2: SD PMIC: register 0x%02lx: coldboot 0x%02x, now 0x%02x\n", i, g_coldbootPmic[i], now[i]);
                    differences++;
                }
            }
            DEBUG("EL2: SD PMIC: %lu registers differ from coldboot\n", differences);
        }

        // What the card's supplies, its pins, its clocks and the controller look like. The PMIC only if the driver's
        // I2C is set up (in a session, past Initialize's power-off)
        void DumpHardwareState(const char *when, bool readPmic)
        {
            constexpr uintptr_t CarPllpBase         = 0x0A0;
            constexpr uintptr_t CarPllpMisc         = 0x0AC;
            constexpr uintptr_t CarPllc4Misc        = 0x5A8;
            constexpr uintptr_t GpioIn              = 0x30;
            constexpr uintptr_t ApbMiscSdmmc1Lpbk   = 0x8D4; // APB_MISC_GP_SDMMC1_CLK_LPBK_CONTROL
            constexpr u32 PmcPwrDet                 = 0x48;  // APBDEV_PMC_PWR_DET
            constexpr u8 Max77620Ldo2Volt = 0x27, Max77620Ldo2Cfg = 0x28;

            const uintptr_t car = Car(), gpio = Gpio(), apb = ApbMisc();

            if (readPmic) {
                u8 ldo2Volt = 0, ldo2Cfg = 0;
                const bool voltRead = sdmmc::impl::i2c_impl::Query(&ldo2Volt, 1, sdmmc::impl::i2c_impl::Port_5, Max77620Address, Max77620Ldo2Volt);
                const bool cfgRead = sdmmc::impl::i2c_impl::Query(&ldo2Cfg, 1, sdmmc::impl::i2c_impl::Port_5, Max77620Address, Max77620Ldo2Cfg);
                DEBUG(
                    "EL2: SD state (%s): LDO2 volt 0x%02x%s cfg 0x%02x%s\n",
                    when, ldo2Volt, voltRead ? "" : " (read failed)", ldo2Cfg, cfgRead ? "" : " (read failed)"
                );
            }
            DEBUG(
                "EL2: SD state (%s): PMC no_iopower 0x%x pwr_det 0x%x pwr_det_val 0x%x dpd 0x%x/0x%x, "
                "GPIO E cnf/oe/out/in 0x%x/0x%x/0x%x/0x%x M 0x%x/0x%x/0x%x/0x%x\n",
                when, ReadPmc(APBDEV_PMC_NO_IOPOWER), ReadPmc(PmcPwrDet), ReadPmc(APBDEV_PMC_PWR_DET_VAL),
                ReadPmc(APBDEV_PMC_IO_DPD_STATUS), ReadPmc(APBDEV_PMC_IO_DPD2_STATUS),
                reg::Read(gpio + GpioPortE + GpioCnf), reg::Read(gpio + GpioPortE + GpioOe),
                reg::Read(gpio + GpioPortE + GpioOut), reg::Read(gpio + GpioPortE + GpioIn),
                reg::Read(gpio + GpioPortM + GpioCnf), reg::Read(gpio + GpioPortM + GpioOe),
                reg::Read(gpio + GpioPortM + GpioOut), reg::Read(gpio + GpioPortM + GpioIn)
            );
            DEBUG(
                "EL2: SD state (%s): CAR rst l/h 0x%x/0x%x enb l/h/y 0x%x/0x%x/0x%x src sdmmc1/tm/i2c5 0x%x/0x%x/0x%x "
                "pllp 0x%x/0x%x pllc4 0x%x/0x%x\n",
                when, reg::Read(car + CLK_RST_CONTROLLER_RST_DEVICES_L), reg::Read(car + CLK_RST_CONTROLLER_RST_DEVICES_H),
                reg::Read(car + CLK_RST_CONTROLLER_CLK_OUT_ENB_L), reg::Read(car + CLK_RST_CONTROLLER_CLK_OUT_ENB_H),
                reg::Read(car + CLK_RST_CONTROLLER_CLK_OUT_ENB_Y), reg::Read(car + CLK_RST_CONTROLLER_CLK_SOURCE_SDMMC1),
                reg::Read(car + CLK_RST_CONTROLLER_CLK_SOURCE_SDMMC_LEGACY_TM), reg::Read(car + CLK_RST_CONTROLLER_CLK_SOURCE_I2C5),
                reg::Read(car + CarPllpBase), reg::Read(car + CarPllpMisc),
                reg::Read(car + CLK_RST_CONTROLLER_PLLC4_BASE), reg::Read(car + CarPllc4Misc)
            );
            DEBUG(
                "EL2: SD state (%s): pinmux clk/cmd/d3/d2/d1/d0/dmic3 0x%x/0x%x/0x%x/0x%x/0x%x/0x%x/0x%x, "
                "pad cfg 0x%x, lpbk 0x%x\n",
                when, reg::Read(apb + PinmuxRegisters[0]), reg::Read(apb + PinmuxRegisters[1]), reg::Read(apb + PinmuxRegisters[2]),
                reg::Read(apb + PinmuxRegisters[3]), reg::Read(apb + PinmuxRegisters[4]), reg::Read(apb + PinmuxRegisters[5]),
                reg::Read(apb + PinmuxRegisters[6]), reg::Read(apb + APB_MISC_GP_SDMMC1_PAD_CFGPADCTRL), reg::Read(apb + ApbMiscSdmmc1Lpbk)
            );
            // The memory controller: clients held off memory (hot reset, as for deep sleep), errors (SDMMC1's DMA)
            const auto mc = [](uintptr_t offset) { return sd_card_glue::AccessSecureRegister(McPhysicalAddress + offset).value_or(0xFFFFFFFFu); };
            DEBUG(
                "EL2: SD state (%s): MC hot reset ctrl/status 0x%x/0x%x, 1: 0x%x/0x%x; int 0x%x err 0x%x at 0x%x\n",
                when, mc(MC_CLIENT_HOTRESET_CTRL), mc(MC_CLIENT_HOTRESET_STATUS), mc(MC_CLIENT_HOTRESET_CTRL_1),
                mc(MC_CLIENT_HOTRESET_STATUS_1), mc(MC_INTSTATUS), mc(MC_ERR_STATUS), mc(MC_ERR_ADR)
            );
            // What Horizon's boot sysmodule checks (PLLU, UTMIP: it reboots otherwise) and the memory clock's source
            DEBUG(
                "EL2: SD state (%s): CAR pllu 0x%x utmip cfg2 0x%x emc src 0x%x\n",
                when, reg::Read(car + 0xC0), reg::Read(car + 0x480), reg::Read(car + 0x19C)
            );

            // A register access to a controller held in reset or without its clock never completes: the core hangs
            const u32 rstL = reg::Read(car + CLK_RST_CONTROLLER_RST_DEVICES_L), enbL = reg::Read(car + CLK_RST_CONTROLLER_CLK_OUT_ENB_L);
            if ((rstL & CarSdmmc1Bit) != 0 || (enbL & CarSdmmc1Bit) == 0) {
                DEBUG("EL2: SD state (%s): SDMMC1 in reset or unclocked\n", when);
                return;
            }
            const uintptr_t sdmmc = dd::QueryIoMapping(SdCommandProxy::RegistersPhysicalAddress, 0x200);
            DEBUG(
                "EL2: SD state (%s): SDMMC1 present 0x%x hostctl 0x%x clkctl 0x%x int 0x%x hostctl2 0x%x "
                "vendor_clk 0x%x comppad 0x%x autocal cfg 0x%x status 0x%x\n",
                when, reg::Read(sdmmc + 0x24), reg::Read(sdmmc + 0x28), reg::Read(sdmmc + 0x2C), reg::Read(sdmmc + 0x30),
                reg::Read(sdmmc + 0x3C), reg::Read(sdmmc + 0x100), reg::Read(sdmmc + 0x1E0), reg::Read(sdmmc + 0x1E4),
                reg::Read(sdmmc + 0x1EC)
            );
        }

        Result ActivateCard()
        {
            const Result result = sdmmc::Activate(Port);
            if (R_FAILED(result)) {
                // Each startup attempt the driver made: "S <bus width> <speed mode>:<result>"
                sdmmc::ErrorInfo errorInfo{};
                char errorLog[0x100] = "";
                size_t errorLogSize = 0;
                sdmmc::GetAndClearErrorInfo(&errorInfo, &errorLogSize, errorLog, sizeof(errorLog) - 1, Port);
                errorLog[std::min(errorLogSize, sizeof(errorLog) - 1)] = '\0';
                DEBUG("EL2: SD card: %u activation failures, error log: %s\n", errorInfo.num_activation_failures, errorLog);
                DumpHardwareState("activation failed", true);
                R_THROW(result);
            }
            g_session.cardActive = true;
            DumpHardwareState("activated", true);

            R_TRY(sdmmc::GetDeviceMemoryCapacity(&g_session.sectorCount, Port));
            R_TRY(sdmmc::CheckSdCardConnection(&g_session.speedMode, &g_session.busWidth, Port));
            R_TRY(sd_card_glue::GetRca(&g_session.rca));
            R_SUCCEED();
        }

        void FinalizeImpl(SdCard::FinalState finalState)
        {
            // With the very same code as Horizon's driver, see above
            if (finalState == SdCard::FinalState::Selected && g_session.cardActive) {
                sdmmc::PutSdCardToSleep(Port);
            } else {
                sdmmc::Deactivate(Port);
            }
            g_session.cardActive = false;

            RestoreHardwareState(g_session.saved);
            UnmapIdentity();
            g_session.active = false;
        }

        Result ReadWrite(u32 sector, u32 count, uintptr_t physicalAddress, bool isRead)
        {
            ENSURE(g_session.active);
            R_UNLESS(g_session.cardActive, sdmmc::ResultNotActivated());

            const size_t size = static_cast<size_t>(count) * SdCard::SectorSize;
            CheckBuffer(physicalAddress, size);
            MapIdentity(physicalAddress, size);

            void *buffer = reinterpret_cast<void *>(physicalAddress);
            if (isRead) {
                R_RETURN(sdmmc::Read(buffer, size, Port, sector, count));
            } else {
                R_RETURN(sdmmc::Write(Port, sector, count, buffer, size));
            }
        }

    }

    Result SdCard::Initialize()
    {
        // Any core, the others not running the guests (boot core before they start or resume, or Horizon stopped)
        ENSURE(!g_session.active);

        const uintptr_t dmaWindow = GetDmaWindow();
        if (dmaWindow == 0) {
            DEBUG("EL2: SD card: the boot chain set no DMA window aside\n");
            R_THROW(sdmmc::ResultNoDevice());
        }

        // The SMMU is enabled, but SDMMC1's ASID register is lost in deep sleep (Horizon's kernel restores it once
        // it resumes): until then, SDMMC1 uses physical addresses. Check, rather than DMA who knows where.
        const auto asid = sd_card_glue::AccessSecureRegister(McPhysicalAddress + MC_SMMU_SDMMC1A_ASID);
        if (!asid.has_value() || (*asid & BIT(31)) != 0) {
            DEBUG("EL2: SD card: SDMMC1 is behind the SMMU (ASID register 0x%x), not using it\n", asid.value_or(0xFFFFFFFFu));
            R_THROW(sdmmc::ResultNoDevice());
        }

        g_session = {};
        g_session.dmaWindow = dmaWindow;
        sd_card_glue::ResetDriverState();
        LogTimerCheck();
        MapIdentity(dmaWindow, bootInfo.dmaWindowSize);

        HardwareState &s = g_session.saved;
        SaveHardwareState(s);
        DumpHardwareState("found", false);
        LogPinStateDiff();

        // The PMIC (LDO2, the card's I/O supply) is on I2C5. Then, whatever state Horizon left the card in (powered,
        // initialized, maybe at 1.8V signalling, which only a power cycle undoes), power it off: the driver always
        // starts from a card that's off.
        EnableI2c5();
        ConfigureInitialPinmux();

        sd_card_glue::PowerOffCard();
        LogPmicDiff();
        LogMax77621Diff();

        sdmmc::Initialize(Port);
        sdmmc::SetSdCardWorkBuffer(Port, reinterpret_cast<void *>(dmaWindow), sdmmc::SdCardWorkBufferSize);
        g_session.active = true;

        const Result result = ActivateCard();
        if (R_FAILED(result)) {
            DEBUG("EL2: SD card: activation failed (0x%x)\n", result.GetValue());
            FinalizeImpl(FinalState::PoweredOff);
            R_THROW(result);
        }

        R_SUCCEED();
    }

    Result SdCard::Restart()
    {
        ENSURE(g_session.active);

        // Powers the card off (the driver's shutdown path), then on and initializes it again
        sdmmc::Deactivate(Port);
        g_session.cardActive = false;
        R_RETURN(ActivateCard());
    }

    u32 SdCard::GetSectorCount()
    {
        return g_session.sectorCount;
    }

    SdCard::SpeedMode SdCard::GetSpeedMode()
    {
        return static_cast<SpeedMode>(g_session.speedMode);
    }

    const char *SdCard::GetSpeedModeName()
    {
        switch (GetSpeedMode()) {
            case SpeedMode::DefaultSpeed:   return "default speed";
            case SpeedMode::HighSpeed:      return "high speed";
            case SpeedMode::Sdr12:          return "SDR12";
            case SpeedMode::Sdr25:          return "SDR25";
            case SpeedMode::Sdr50:          return "SDR50";
            case SpeedMode::Sdr104:         return "SDR104";
            case SpeedMode::Ddr50:          return "DDR50";
            default:                        return "unknown";
        }
    }

    u16 SdCard::GetRca()
    {
        return g_session.rca;
    }

    Result SdCard::Read(u32 sector, u32 count, uintptr_t physicalAddress)
    {
        R_RETURN(ReadWrite(sector, count, physicalAddress, true));
    }

    Result SdCard::Write(u32 sector, u32 count, uintptr_t physicalAddress)
    {
        R_RETURN(ReadWrite(sector, count, physicalAddress, false));
    }

    uintptr_t SdCard::GetDmaBufferAddress()
    {
        const uintptr_t window = GetDmaWindow();
        return window != 0 ? window + WorkBufferAreaSize : 0;
    }

    size_t SdCard::GetDmaBufferSize()
    {
        return GetDmaWindow() != 0 ? bootInfo.dmaWindowSize - WorkBufferAreaSize : 0;
    }

#if THERMOSPHERE_SD_SELFTEST
    void SdCard::LogHardwareState(const char *when)
    {
        ENSURE(!g_session.active && currentCoreCtx->IsBootCore());
        DumpHardwareState(when, false);
    }
#endif

    bool SdCard::Finalize(FinalState finalState)
    {
        ENSURE(g_session.active);

        const bool selected = finalState == FinalState::Selected && g_session.cardActive;
        const std::optional<u16> guestRca = SdCommandProxy::GetGuestRca();
        if (selected) {
            DEBUG(
                "EL2: SD card: finalizing, card left selected, RCA 0x%04x (Horizon's: 0x%04x)\n",
                g_session.rca, guestRca.value_or(0)
            );
            SdCommandProxy::SetCardRca(g_session.rca);
        } else {
            DEBUG("EL2: SD card: finalizing, card powered off\n");
        }

        FinalizeImpl(finalState);
        return selected || finalState == FinalState::PoweredOff;
    }

    namespace {

        // The clock and reset controller's banks of device clock enables and resets (OUT_ENB, RST_DEVICES) and their
        // set/clear registers
        struct CarBank {
            char name;
            uintptr_t enb, rst, enbSet, rstClr;
        };
        constexpr CarBank CarBanks[] = {
            {'L', CLK_RST_CONTROLLER_CLK_OUT_ENB_L, CLK_RST_CONTROLLER_RST_DEVICES_L, CLK_RST_CONTROLLER_CLK_ENB_L_SET, CLK_RST_CONTROLLER_RST_DEV_L_CLR},
            {'H', CLK_RST_CONTROLLER_CLK_OUT_ENB_H, CLK_RST_CONTROLLER_RST_DEVICES_H, CLK_RST_CONTROLLER_CLK_ENB_H_SET, CLK_RST_CONTROLLER_RST_DEV_H_CLR},
            {'U', CLK_RST_CONTROLLER_CLK_OUT_ENB_U, CLK_RST_CONTROLLER_RST_DEVICES_U, CLK_RST_CONTROLLER_CLK_ENB_U_SET, CLK_RST_CONTROLLER_RST_DEV_U_CLR},
            {'V', CLK_RST_CONTROLLER_CLK_OUT_ENB_V, CLK_RST_CONTROLLER_RST_DEVICES_V, CLK_RST_CONTROLLER_CLK_ENB_V_SET, CLK_RST_CONTROLLER_RST_DEV_V_CLR},
            {'W', CLK_RST_CONTROLLER_CLK_OUT_ENB_W, CLK_RST_CONTROLLER_RST_DEVICES_W, CLK_RST_CONTROLLER_CLK_ENB_W_SET, CLK_RST_CONTROLLER_RST_DEV_W_CLR},
            {'X', CLK_RST_CONTROLLER_CLK_OUT_ENB_X, CLK_RST_CONTROLLER_RST_DEVICES_X, CLK_RST_CONTROLLER_CLK_ENB_X_SET, CLK_RST_CONTROLLER_RST_DEV_X_CLR},
            {'Y', CLK_RST_CONTROLLER_CLK_OUT_ENB_Y, CLK_RST_CONTROLLER_RST_DEVICES_Y, CLK_RST_CONTROLLER_CLK_ENB_Y_SET, CLK_RST_CONTROLLER_RST_DEV_Y_CLR},
        };
        u32 g_coldbootClockEnables[std::size(CarBanks)], g_coldbootResets[std::size(CarBanks)];
        bool g_coldbootClocksValid;

        // Development aid: the clock and reset controller's and the PMC's registers as the boot chain left them (the
        // PMC's through the secure monitor: what it lets us read), compared before the other instance starts
        constexpr size_t CarWords = 0x800 / sizeof(u32), PmcWords = 0x600 / sizeof(u32);
        constexpr uintptr_t PmcBase = 0x7000E400;
        [[maybe_unused]] u32 g_coldbootCar[CarWords], g_coldbootPmc[PmcWords];
        [[maybe_unused]] u32 g_coldbootPmcReadable[PmcWords / 32];

        [[maybe_unused]] void SaveDeviceRegisters()
        {
            const uintptr_t car = Car();
            for (size_t i = 0; i < CarWords; i++) {
                g_coldbootCar[i] = reg::Read(car + i * sizeof(u32));
            }
            for (size_t i = 0; i < PmcWords; i++) {
                const auto value = sd_card_glue::AccessSecureRegister(PmcBase + i * sizeof(u32));
                g_coldbootPmc[i] = value.value_or(0);
                if (value.has_value()) {
                    g_coldbootPmcReadable[i / 32] |= BIT(i % 32);
                }
            }
        }

    }

    void SaveColdbootPinState()
    {
        ENSURE(CoreContext::IsColdboot() && currentCoreCtx->IsBootCore());
        ReadPinState(g_coldbootPinState);
        g_coldbootPinStateValid = true;

        const uintptr_t car = Car();
        for (size_t i = 0; i < std::size(CarBanks); i++) {
            g_coldbootClockEnables[i] = reg::Read(car + CarBanks[i].enb);
            g_coldbootResets[i] = reg::Read(car + CarBanks[i].rst);
        }
        g_coldbootClocksValid = true;
#if THERMOSPHERE_SD_SELFTEST
        SaveDeviceRegisters();
#endif
    }

    void RestoreColdbootClocks()
    {
        ENSURE(g_coldbootClocksValid && currentCoreCtx->IsBootCore());
        /*
            Only what the boot chain left on and the wake didn't: the device clocks it enabled (CL-DVFS, I2C1, I2C5...,
            which a cold-booting Horizon's drivers use straight away: a register access to a device without its clock
            stalls the bus), then those devices out of reset. What the wake turned on stays on.
        */
        const uintptr_t car = Car();
        u32 enabled[std::size(CarBanks)], released[std::size(CarBanks)];
        for (size_t i = 0; i < std::size(CarBanks); i++) {
            enabled[i] = g_coldbootClockEnables[i] & ~reg::Read(car + CarBanks[i].enb);
            if (enabled[i] != 0) {
                reg::Write(car + CarBanks[i].enbSet, enabled[i]);
            }
        }
        reg::Read(car + CLK_RST_CONTROLLER_CLK_OUT_ENB_L);
        util::WaitMicroSeconds(2);
        for (size_t i = 0; i < std::size(CarBanks); i++) {
            released[i] = reg::Read(car + CarBanks[i].rst) & ~g_coldbootResets[i];
            if (released[i] != 0) {
                reg::Write(car + CarBanks[i].rstClr, released[i]);
            }
        }
        reg::Read(car + CLK_RST_CONTROLLER_RST_DEVICES_L);
        for (size_t i = 0; i < std::size(CarBanks); i++) {
            const u32 enb = reg::Read(car + CarBanks[i].enb), rst = reg::Read(car + CarBanks[i].rst);
            DEBUG(
                "EL2: clocks %c: enabled 0x%08x, out of reset 0x%08x; now enb 0x%08x rst 0x%08x (coldboot 0x%08x 0x%08x)\n",
                CarBanks[i].name, enabled[i], released[i], enb, rst, g_coldbootClockEnables[i], g_coldbootResets[i]
            );
        }
    }

#if THERMOSPHERE_SD_SELFTEST
    void LogDeviceRegistersDiff()
    {
        ENSURE(currentCoreCtx->IsBootCore());
        const uintptr_t car = Car();
        size_t differences = 0;
        for (size_t i = 0; i < CarWords; i++) {
            const u32 now = reg::Read(car + i * sizeof(u32));
            if (now != g_coldbootCar[i]) {
                DEBUG("EL2: CAR 0x%03lx: coldboot 0x%08x, now 0x%08x\n", i * sizeof(u32), g_coldbootCar[i], now);
                differences++;
            }
        }
        for (size_t i = 0; i < PmcWords; i++) {
            if ((g_coldbootPmcReadable[i / 32] & BIT(i % 32)) == 0) {
                continue;
            }
            const u32 now = sd_card_glue::AccessSecureRegister(PmcBase + i * sizeof(u32)).value_or(0xFFFFFFFFu);
            if (now != g_coldbootPmc[i]) {
                DEBUG("EL2: PMC 0x%03lx: coldboot 0x%08x, now 0x%08x\n", i * sizeof(u32), g_coldbootPmc[i], now);
                differences++;
            }
        }
        DEBUG("EL2: CAR and PMC: %lu registers differ from coldboot\n", differences);
    }
#endif

    void RestoreColdbootPinState()
    {
        ENSURE(g_coldbootPinStateValid && currentCoreCtx->IsBootCore());
        DEBUG("EL2: pins as on coldboot again: %lu registers changed\n", WritePinState(g_coldbootPinState));

        /*
            Deep sleep parks the eMMC's and the game card's pads (they hold their levels, the eMMC sees nothing), until
            their MISC2PMC_EMMC4/EMMC2_ALL_PARK bits (14:13 of APB_MISC_GP_EMMC4/EMMC2_PAD_CFGPADCTRL) are cleared. A
            driver that wakes from sleep does it (SdmmcController::Awaken's ClearPadParked); one that starts from scratch
            doesn't, the bits being set on coldboot too, where they don't hold anything yet. The same value as on
            coldboot is not enough then: cleared, as the waking driver does it.
        */
        const uintptr_t apb = ApbMisc();
        constexpr u32 ParkBits = 0x3u << 13;
        for (const uintptr_t padCtrl : {APB_MISC_GP_EMMC4_PAD_CFGPADCTRL, APB_MISC_GP_EMMC2_PAD_CFGPADCTRL}) {
            const u32 value = reg::Read(apb + padCtrl);
            reg::Write(apb + padCtrl, value & ~ParkBits);
            DEBUG("EL2: pads unparked: 0x%03lx 0x%x -> 0x%x\n", padCtrl, value, reg::Read(apb + padCtrl));
        }
    }

    void ClearPmicWakeInterrupts()
    {
        ENSURE(!g_session.active && currentCoreCtx->IsBootCore());
        constexpr u8 Max77620RtcAddress = 0x68;
        constexpr u8 OnOffIrq = 0x0B, NvErc = 0x0C, PowerStatus = 0x15, RtcInt = 0x00, RtcIntMask = 0x01;

        // I2C5, which the wake leaves in reset with its clock off: as found afterwards
        const uintptr_t car = Car();
        const u32 rstH = reg::Read(car + CLK_RST_CONTROLLER_RST_DEVICES_H), enbH = reg::Read(car + CLK_RST_CONTROLLER_CLK_OUT_ENB_H);
        const u32 sourceI2c5 = reg::Read(car + CLK_RST_CONTROLLER_CLK_SOURCE_I2C5);
        sd_card_glue::ResetDriverState();
        EnableI2c5();
        // As the SD card driver does before its first PMIC access (its I2C driver's state was just reset)
        constexpr uintptr_t I2c5PhysicalAddress = 0x7000D000;
        sdmmc::impl::i2c_impl::SetRegisterAddress(sdmmc::impl::i2c_impl::Port_5, dd::QueryIoMapping(I2c5PhysicalAddress, 0x1000));
        sdmmc::impl::i2c_impl::Initialize(sdmmc::impl::i2c_impl::Port_5);

        // Reading the interrupt registers clears them (not the mask, NVERC nor the power status)
        const auto read = [](u8 device, u8 reg) -> int {
            u8 value = 0;
            return sdmmc::impl::i2c_impl::Query(&value, 1, sdmmc::impl::i2c_impl::Port_5, device, reg) ? value : -1;
        };
        const int onOffIrq = read(Max77620Address, OnOffIrq), nvErc = read(Max77620Address, NvErc);
        const int powerStatus = read(Max77620Address, PowerStatus);
        // The RTC's registers are read from a buffer, which a read buffer update (RTCUPDATE0.RBUDR) refreshes first, as
        // Horizon's boot does (a stale one read clears nothing: its interrupt stays up)
        constexpr u8 RtcUpdate0 = 0x04, RtcReadBufferUpdate = 0x10, IrqTop = 0x05;
        const bool updated = sdmmc::impl::i2c_impl::Send(sdmmc::impl::i2c_impl::Port_5, Max77620RtcAddress, RtcUpdate0, &RtcReadBufferUpdate, 1);
        util::WaitMicroSeconds(16'000);
        const int rtcInt = read(Max77620RtcAddress, RtcInt), rtcIntMask = read(Max77620RtcAddress, RtcIntMask);
        const int irqTop = read(Max77620Address, IrqTop);
        DEBUG(
            "EL2: PMIC wake interrupts cleared: on/off irq 0x%x, nverc 0x%x, power status 0x%x, RTC int 0x%x mask 0x%x (update %d), "
            "irq top now 0x%x (-1: unread)\n", onOffIrq, nvErc, powerStatus, rtcInt, rtcIntMask, updated, irqTop
        );

        SetCarBit(CLK_RST_CONTROLLER_RST_DEV_H_SET, CLK_RST_CONTROLLER_RST_DEV_H_CLR, CarI2c5Bit, true);
        reg::Write(car + CLK_RST_CONTROLLER_CLK_SOURCE_I2C5, sourceI2c5);
        SetCarBit(CLK_RST_CONTROLLER_CLK_ENB_H_SET, CLK_RST_CONTROLLER_CLK_ENB_H_CLR, CarI2c5Bit, (enbH & CarI2c5Bit) != 0);
        SetCarBit(CLK_RST_CONTROLLER_RST_DEV_H_SET, CLK_RST_CONTROLLER_RST_DEV_H_CLR, CarI2c5Bit, (rstH & CarI2c5Bit) != 0);
        reg::Read(car + CLK_RST_CONTROLLER_RST_DEVICES_H);
    }

    namespace {

        // Horizon's wake masks while a deep sleep after a swap has only the power button (see QuietenWakeSources)
        std::optional<std::array<u32, 2>> g_savedWakeMasks;

    }

    void QuietenWakeSources()
    {
        // Write 1 to clear
        const auto clear = [](u32 offset) -> u32 {
            const u32 status = sd_card_glue::AccessSecureRegister(PmcBase + offset).value_or(0);
            if (status != 0) {
                sd_card_glue::AccessSecureRegister(PmcBase + offset, 0xFFFFFFFFu, status);
            }
            return status;
        };
        const u32 status = clear(APBDEV_PMC_WAKE_STATUS), status2 = clear(APBDEV_PMC_WAKE2_STATUS);

        // Only the PMIC's line (wake event 51: the power button; its RTC alarm cleared, see ClearPmicWakeInterrupts):
        // the Joy-Cons and the Bluetooth chip, told about the sleep, signal once it takes this long to come, which
        // wakes the console in the dark. Horizon's masks back on wake (see RestoreWakeSources)
        constexpr u32 PwrIntNWake2 = BIT(51 - 32);
        g_savedWakeMasks = {
            sd_card_glue::AccessSecureRegister(PmcBase + APBDEV_PMC_WAKE_MASK).value_or(0),
            sd_card_glue::AccessSecureRegister(PmcBase + APBDEV_PMC_WAKE2_MASK).value_or(0),
        };
        sd_card_glue::AccessSecureRegister(PmcBase + APBDEV_PMC_WAKE_MASK, 0xFFFFFFFFu, 0);
        sd_card_glue::AccessSecureRegister(PmcBase + APBDEV_PMC_WAKE2_MASK, 0xFFFFFFFFu, (*g_savedWakeMasks)[1] & PwrIntNWake2);
        DEBUG(
            "EL2: PMC wake status cleared: 0x%08x/0x%08x; wake masks 0x%08x/0x%08x now 0x%08x/0x%08x\n", status, status2,
            (*g_savedWakeMasks)[0], (*g_savedWakeMasks)[1], sd_card_glue::AccessSecureRegister(PmcBase + APBDEV_PMC_WAKE_MASK).value_or(~0u),
            sd_card_glue::AccessSecureRegister(PmcBase + APBDEV_PMC_WAKE2_MASK).value_or(~0u)
        );
    }

    void RestoreWakeSources()
    {
        if (g_savedWakeMasks.has_value()) {
            sd_card_glue::AccessSecureRegister(PmcBase + APBDEV_PMC_WAKE_MASK, 0xFFFFFFFFu, (*g_savedWakeMasks)[0]);
            sd_card_glue::AccessSecureRegister(PmcBase + APBDEV_PMC_WAKE2_MASK, 0xFFFFFFFFu, (*g_savedWakeMasks)[1]);
            g_savedWakeMasks.reset();
        }
    }

    void LogWakeState(const char *when, bool pmic)
    {
        const auto pmc = [](u32 offset) { return sd_card_glue::AccessSecureRegister(PmcBase + offset).value_or(~0u); };
        DEBUG(
            "EL2: wake state (%s): PMC wake status 0x%08x/0x%08x mask 0x%08x/0x%08x level 0x%08x/0x%08x auto 0x%08x/0x%08x\n", when,
            pmc(APBDEV_PMC_WAKE_STATUS), pmc(APBDEV_PMC_WAKE2_STATUS), pmc(APBDEV_PMC_WAKE_MASK), pmc(APBDEV_PMC_WAKE2_MASK),
            pmc(APBDEV_PMC_WAKE_LVL), pmc(APBDEV_PMC_WAKE2_LVL), pmc(APBDEV_PMC_AUTO_WAKE_LVL_MASK), pmc(APBDEV_PMC_AUTO_WAKE2_LVL_MASK)
        );
        if (!pmic) {
            return;
        }

        // The PMIC's registers that reading doesn't clear (its interrupt ones would be gone for Horizon): I2C5 as in
        // ClearPmicWakeInterrupts, as found afterwards
        constexpr u8 IrqTop = 0x05, IrqTopMask = 0x0D, NvErc = 0x0C, OnOffIrqMask = 0x12, OnOffStatus = 0x15;
        const uintptr_t car = Car();
        const u32 rstH = reg::Read(car + CLK_RST_CONTROLLER_RST_DEVICES_H), enbH = reg::Read(car + CLK_RST_CONTROLLER_CLK_OUT_ENB_H);
        const u32 sourceI2c5 = reg::Read(car + CLK_RST_CONTROLLER_CLK_SOURCE_I2C5);
        sd_card_glue::ResetDriverState();
        EnableI2c5();
        constexpr uintptr_t I2c5PhysicalAddress = 0x7000D000;
        sdmmc::impl::i2c_impl::SetRegisterAddress(sdmmc::impl::i2c_impl::Port_5, dd::QueryIoMapping(I2c5PhysicalAddress, 0x1000));
        sdmmc::impl::i2c_impl::Initialize(sdmmc::impl::i2c_impl::Port_5);
        const auto read = [](u8 reg) -> int {
            u8 value = 0;
            return sdmmc::impl::i2c_impl::Query(&value, 1, sdmmc::impl::i2c_impl::Port_5, Max77620Address, reg) ? value : -1;
        };
        const int irqTop = read(IrqTop), irqTopMask = read(IrqTopMask), nvErc = read(NvErc);
        const int onOffIrqMask = read(OnOffIrqMask), onOffStatus = read(OnOffStatus);
        DEBUG(
            "EL2: wake state (%s): PMIC irq top 0x%x mask 0x%x, on/off irq mask 0x%x, on/off status 0x%x, nverc 0x%x (-1: unread)\n",
            when, irqTop, irqTopMask, onOffIrqMask, onOffStatus, nvErc
        );
        SetCarBit(CLK_RST_CONTROLLER_RST_DEV_H_SET, CLK_RST_CONTROLLER_RST_DEV_H_CLR, CarI2c5Bit, true);
        reg::Write(car + CLK_RST_CONTROLLER_CLK_SOURCE_I2C5, sourceI2c5);
        SetCarBit(CLK_RST_CONTROLLER_CLK_ENB_H_SET, CLK_RST_CONTROLLER_CLK_ENB_H_CLR, CarI2c5Bit, (enbH & CarI2c5Bit) != 0);
        SetCarBit(CLK_RST_CONTROLLER_RST_DEV_H_SET, CLK_RST_CONTROLLER_RST_DEV_H_CLR, CarI2c5Bit, (rstH & CarI2c5Bit) != 0);
        reg::Read(car + CLK_RST_CONTROLLER_RST_DEVICES_H);
    }

#if THERMOSPHERE_SD_SELFTEST

    namespace {

        constexpr u32 SelfTestTransferSectors   = (1u << 20) / SdCard::SectorSize;
        constexpr u32 SelfTestTransfers         = 64;

        // Sector 0's CRC32 as the self-test read it (the live test compares; 0: none yet)
        u32 g_selfTestSector0Crc;

        // The card's size and the speed mode the driver picked, by the coldboot self-test (0: none yet)
        u32 g_coldbootSectorCount;
        sdmmc::SpeedMode g_coldbootSpeedMode;

        // Our log, as saved into the booted instance's swap file (its sectors 1 on, see SaveLogToSwapFile; then the
        // booted instance's coldboot area, see SaveLogLive)
        constexpr size_t SavedLogSize = 32 * 1024;

        u64 GetMicroSeconds()
        {
            cpu::isb();
            return THERMOSPHERE_GET_SYSREG(cntpct_el0) * 1'000'000ul / THERMOSPHERE_GET_SYSREG(cntfrq_el0);
        }

        // What RestoreColdbootPowerState changed, as text
        char g_mmcProbeSummary[768];
        size_t g_mmcProbeSummaryLength;
        constexpr size_t MmcProbeAppendMax = 64; // no snprintf here: every piece appended is shorter than this

        template<typename... Args>
        void AppendMmcProbeSummary(const char *format, Args... args)
        {
            if (g_mmcProbeSummaryLength + MmcProbeAppendMax < sizeof(g_mmcProbeSummary)) {
                const int n = std::sprintf(g_mmcProbeSummary + g_mmcProbeSummaryLength, format, args...);
                g_mmcProbeSummaryLength += static_cast<size_t>(std::max(n, 0));
            }
        }

        // The PMC's I/O pad power as on coldboot, where only SDMMC1's (bit 12, the SD card driver's) was ever off
        void RestoreColdbootIoPower()
        {
            constexpr uintptr_t NoIoPower = 0x7000E400 + APBDEV_PMC_NO_IOPOWER;
            const u32 before = sd_card_glue::AccessSecureRegister(NoIoPower).value_or(0xFFFFFFFFu);
            sd_card_glue::AccessSecureRegister(NoIoPower, ~0x1000u, 0);
            AppendMmcProbeSummary(" no_iopower 0x%x->0x%x", before, sd_card_glue::AccessSecureRegister(NoIoPower).value_or(0xFFFFFFFFu));
        }

        // PMIC registers back to their coldboot values (those that differ), over I2C5 set up from scratch
        void RestoreColdbootPmic(std::initializer_list<u8> registers)
        {
            using namespace sdmmc::impl;
            if (!g_coldbootPmicValid) {
                AppendMmcProbeSummary(" no coldboot PMIC values");
                return;
            }
            sd_card_glue::ResetDriverState();
            EnableI2c5();
            i2c_impl::SetRegisterAddress(i2c_impl::Port_5, dd::QueryIoMapping(0x7000D000, 0x1000));
            i2c_impl::Initialize(i2c_impl::Port_5);
            for (const u8 r : registers) {
                u8 value = 0;
                if (!i2c_impl::Query(&value, 1, i2c_impl::Port_5, Max77620Address, r)) {
                    AppendMmcProbeSummary(" pmic[0x%x] unread", r);
                } else if (value != g_coldbootPmic[r]) {
                    const bool written = i2c_impl::Send(i2c_impl::Port_5, Max77620Address, r, &g_coldbootPmic[r], 1);
                    AppendMmcProbeSummary(" pmic[0x%x] 0x%x->0x%x%s", r, value, g_coldbootPmic[r], written ? "" : " (failed)");
                }
            }
            // Regulators ramping up
            WaitMicroSeconds(10000);
        }

        u32 Crc32(const volatile u8 *data, size_t size)
        {
            u32 crc = 0xFFFFFFFFu;
            for (size_t i = 0; i < size; i++) {
                crc ^= data[i];
                for (u32 bit = 0; bit < 8; bit++) {
                    crc = (crc >> 1) ^ (0xEDB88320u & -(crc & 1));
                }
            }
            return ~crc;
        }

    }

    /*
        Read only. Initializes the card (power cycle included), logs its capacity, speed mode and RCA; power-cycles
        and initializes it again, logs the RCA it hands out then (whether the card's RCA is stable); reads sector 0
        and logs its CRC32 and boot signature; reads the first 64MB in 1MB transfers into the DMA window and logs the
        throughput; finalizes. If Horizon then reports the SD card as removed, it didn't find the card as it left it.
    */
    void SdCard::RunSelfTest()
    {
        // Hand the card back the way FS expects it: powered off before Horizon starts (it identifies the card itself),
        // or if FS's hot swap hook powered it down on its way to sleep (it identifies the card again on wake); selected
        // otherwise (FS without the hook, on wake). If the hook refused (the card may be in use), leave it alone.
        const bool coldboot = CoreContext::IsColdboot();
        const auto fsSleepResult = HotSwap::GetFsSleepResult();
        if (!coldboot && fsSleepResult.has_value() && *fsSleepResult != 0) {
            DEBUG("EL2: SD self-test: skipped, FS didn't let go of the card (0x%lx)\n", *fsSleepResult);
            return;
        }
        const FinalState finalState = coldboot || fsSleepResult.has_value() ? FinalState::PoweredOff : FinalState::Selected;
        const char *finalStateName = finalState == FinalState::PoweredOff ? "PoweredOff" : "Selected";

        DEBUG("EL2: SD self-test (%s): start (read only), will leave the card %s\n", coldboot ? "coldboot" : "wake", finalStateName);

        u64 start = GetMicroSeconds();
        Result result = Initialize();
        if (R_FAILED(result)) {
            // Whether a second try right after works tells a transient (settling) failure from a configuration one
            DEBUG("EL2: SD self-test: Initialize failed (0x%x), trying again in 500 ms\n", result.GetValue());
            for (const u64 waitStart = GetMicroSeconds(); GetMicroSeconds() - waitStart < 500'000;) {
            }
            start = GetMicroSeconds();
            result = Initialize();
        }
        if (R_FAILED(result)) {
            DEBUG("EL2: SD self-test: Initialize failed (0x%x)\n", result.GetValue());
            return;
        }
        DEBUG(
            "EL2: SD self-test: initialized in %lu ms: %u sectors (%u MB), %s, %u-bit, RCA 0x%04x\n",
            (GetMicroSeconds() - start) / 1000, GetSectorCount(), GetSectorCount() / 2048, GetSpeedModeName(),
            g_session.busWidth == sdmmc::BusWidth_4Bit ? 4 : g_session.busWidth == sdmmc::BusWidth_8Bit ? 8 : 1, GetRca()
        );
        if (coldboot) {
            g_coldbootSectorCount = GetSectorCount();
            g_coldbootSpeedMode = g_session.speedMode;
        }

        const u16 firstRca = GetRca();
        start = GetMicroSeconds();
        result = Restart();
        if (R_FAILED(result)) {
            DEBUG("EL2: SD self-test: power cycle + init failed (0x%x)\n", result.GetValue());
            Finalize(finalState);
            return;
        }
        DEBUG(
            "EL2: SD self-test: power cycle + init again in %lu ms: RCA 0x%04x (%s), %s\n",
            (GetMicroSeconds() - start) / 1000, GetRca(), GetRca() == firstRca ? "same" : "DIFFERENT", GetSpeedModeName()
        );

        const uintptr_t buffer = GetDmaBufferAddress();
        ENSURE(GetDmaBufferSize() >= SelfTestTransferSectors * SectorSize);

        result = Read(0, 1, buffer);
        if (R_SUCCEEDED(result)) {
            const volatile u8 *sector0 = reinterpret_cast<const volatile u8 *>(buffer);
            g_selfTestSector0Crc = Crc32(sector0, SectorSize);
            DEBUG(
                "EL2: SD self-test: sector 0 CRC32 0x%08x, signature %02x %02x\n",
                g_selfTestSector0Crc, sector0[510], sector0[511]
            );
        } else {
            DEBUG("EL2: SD self-test: reading sector 0 failed (0x%x)\n", result.GetValue());
        }

        u32 done = 0;
        start = GetMicroSeconds();
        for (; done < SelfTestTransfers && R_SUCCEEDED(result); done++) {
            result = Read(done * SelfTestTransferSectors, SelfTestTransferSectors, buffer);
        }
        const u64 elapsed = GetMicroSeconds() - start;
        if (R_FAILED(result)) {
            DEBUG("EL2: SD self-test: read of MB %u failed (0x%x)\n", done - 1, result.GetValue());
        } else {
            // In hundredths of MB/s
            const u64 rate = elapsed != 0 ? SelfTestTransfers * 100ul * 1'000'000ul / elapsed : 0;
            DEBUG(
                "EL2: SD self-test: read %u MB in %lu us: %lu.%02lu MB/s\n",
                SelfTestTransfers, elapsed, rate / 100, rate % 100
            );
        }

        Finalize(finalState);
        DEBUG("EL2: SD self-test: done (final state: %s), RCA 0x%04x\n", finalStateName, GetRca());
    }

    namespace {

        // The SD host controller's registers, from SDMMC1's start (see libvapours' SdHostStandardRegisters)
        constexpr uintptr_t SdSdmaAddress       = 0x00;
        constexpr uintptr_t SdBlockSizeCount    = 0x04;  // block size (16 bits), then block count (16)
        constexpr uintptr_t SdArgument          = 0x08;
        constexpr uintptr_t SdTransferCommand   = 0x0C;  // transfer mode (16), then command (16): writing the command issues it
        constexpr uintptr_t SdResponse          = 0x10;
        constexpr uintptr_t SdPresentState      = 0x24;
        constexpr uintptr_t SdHostControl       = 0x28;  // host control (8), power control, block gap control, wake-up control
        constexpr uintptr_t SdClockControl      = 0x2C;  // 16 bits: internal clock enable/stable, SD clock enable, divisor
        constexpr uintptr_t SdSoftwareReset     = 0x2F;  // 8 bits
        constexpr uintptr_t SdIntStatus         = 0x30;  // normal (16), error (16): write 1 to clear
        constexpr uintptr_t SdIntStatusEnable   = 0x34;
        constexpr uintptr_t SdIntSignalEnable   = 0x38;
        constexpr uintptr_t SdAdmaAddress       = 0x58;  // and its upper half at 0x5C: the SDMA address in host version 4 mode

        constexpr u32 PresentCommandInhibit = BIT(0), PresentDataInhibit = BIT(1), PresentDat0 = BIT(20);
        constexpr u16 SdClockEnable = BIT(2);
        constexpr u32 IntCommandComplete = BIT(0), IntTransferComplete = BIT(1), IntDmaInterrupt = BIT(3), IntError = BIT(15);
        // Command complete, transfer complete, DMA interrupt; every error
        constexpr u32 LiveStatusEnable = 0x03FF0000 | IntCommandComplete | IntTransferComplete | IntDmaInterrupt;
        constexpr u32 SdmaBoundary = 512 * 1024; // BLOCK_SIZE_SDMA_BUFFER_BOUNDARY 512KB = 7, as Horizon's driver
        constexpr u32 CardStateTransfer = 4;
        constexpr u32 LiveTransferSectors = (1u << 20) / SdCard::SectorSize;
        constexpr u32 LiveTransfers = 64;

        // Command register: index, response with CRC and index checks (48 bits, busy after it or not), data or not
        constexpr u16 MakeCommand(u32 index, bool busy, bool data)
        {
            return static_cast<u16>((index << 8) | (data ? 0x20 : 0) | 0x18 | (busy ? 3 : 2));
        }

        // Transfer mode: SDMA, block count, auto CMD12, multiple blocks; read (0x10) or write
        constexpr u16 LiveTransferMode = 0x01 | 0x02 | 0x04 | 0x20;
        constexpr u16 LiveReadDirection = 0x10;

        enum LiveTestResult : u64 {
            LiveTestResult_Success          = 0,
            LiveTestResult_CouldNotStop     = 1,
            LiveTestResult_ControllerOff    = 2,
            LiveTestResult_NotIdle          = 3,
            LiveTestResult_NoRca            = 4,
            LiveTestResult_NotTransferState = 5,
            LiveTestResult_CommandFailed    = 6,
            LiveTestResult_ReadFailed       = 7,
            LiveTestResult_NoDmaWindow      = 8,
            LiveTestResult_SmmuAccess       = 9,
            LiveTestResult_NoSwapFile       = 10,
            LiveTestResult_SwapFileMismatch = 11,
            LiveTestResult_WriteFailed      = 12,
            LiveTestResult_VerifyFailed     = 13,
        };

        void WaitLiveMicroSeconds(u64 us)
        {
            for (const u64 start = GetMicroSeconds(); GetMicroSeconds() - start < us;) {
            }
        }

        // Waits for any of the bits in mask (or an error) in the interrupt status; follows SDMA boundaries on the way
        bool WaitLiveStatus(uintptr_t sd, u32 mask, u64 timeoutUs, uintptr_t *nextSdmaAddress, u32 *outStatus)
        {
            const u64 start = GetMicroSeconds();
            for (;;) {
                const u32 status = reg::Read(sd + SdIntStatus);
                if ((status & IntDmaInterrupt) != 0 && nextSdmaAddress != nullptr) {
                    reg::Write(sd + SdIntStatus, IntDmaInterrupt);
                    reg::Write(sd + SdAdmaAddress, static_cast<u32>(*nextSdmaAddress));
                    reg::Write(sd + SdAdmaAddress + 4, static_cast<u32>(static_cast<u64>(*nextSdmaAddress) >> 32));
                    *nextSdmaAddress += SdmaBoundary;
                    continue;
                }
                if ((status & (mask | IntError)) != 0) {
                    *outStatus = status;
                    return (status & IntError) == 0;
                }
                if (GetMicroSeconds() - start > timeoutUs) {
                    *outStatus = status;
                    return false;
                }
            }
        }

        bool IssueLiveCommand(uintptr_t sd, u16 command, u32 argument, u16 transferMode, u32 *outResponse, u32 *outStatus)
        {
            reg::Write(sd + SdArgument, argument);
            reg::Write(sd + SdTransferCommand, transferMode | (static_cast<u32>(command) << 16));
            const bool ok = WaitLiveStatus(sd, IntCommandComplete, 100'000, nullptr, outStatus);
            *outResponse = reg::Read(sd + SdResponse);
            reg::Write(sd + SdIntStatus, IntCommandComplete);
            return ok;
        }

        // After a failed transfer: CMD and DAT lines reset, then CMD12 so that the card is back in the transfer state
        void RecoverLive(uintptr_t sd)
        {
            reg::Write(sd + SdIntStatus, 0xFFFFFFFFu);
            *reinterpret_cast<volatile u8 *>(sd + SdSoftwareReset) = 0x06;
            for (const u64 start = GetMicroSeconds(); (*reinterpret_cast<volatile u8 *>(sd + SdSoftwareReset) & 0x06) != 0;) {
                if (GetMicroSeconds() - start > 100'000) {
                    break;
                }
            }
            u32 response = 0, status = 0;
            IssueLiveCommand(sd, MakeCommand(12, true, false), 0, 0, &response, &status);
            WaitLiveStatus(sd, IntTransferComplete, 100'000, nullptr, &status);
            reg::Write(sd + SdIntStatus, 0xFFFFFFFFu);
        }

        /*
            The card used as Horizon has it, while Horizon is stopped: no initialization, no power cycle, Horizon's RCA.

            Begin stops Horizon on every other core (this one is in a trap of Horizon's), waits for the controller to be
            idle (no command or data in flight, every interrupt status taken care of by Horizon), and takes it over:
            - Horizon's FS reaches memory through the SMMU (device virtual addresses), our buffers are physical: SDMMC1
              bypasses the SMMU meanwhile (as before Horizon starts; exosphere lets this register be written, Horizon's
              drivers do);
            - our interrupts are polled, none reaches the GIC;
            - Horizon's driver saves power, the card's clock only runs around its commands (as libvapours'
              IssueCommand): it runs throughout;
            - the registers Horizon set for its next command are saved.
            Then it checks the card is in the transfer state at Horizon's RCA (CMD13). End puts everything back and lets
            Horizon go on. Transfers are CMD18/CMD25 with SDMA and auto CMD12, as Horizon's driver does them.
        */
        class LiveSession {
            private:
                uintptr_t m_sd = 0;
                bool m_stopped = false, m_taken = false;
                u16 m_rca = 0;
                u64 m_stoppedAt = 0;
                u32 m_savedAsid = 0;
                u32 m_savedSdma = 0, m_savedBlockSize = 0, m_savedArgument = 0, m_savedStatusEnable = 0, m_savedSignalEnable = 0;
                u32 m_savedAdmaLow = 0, m_savedAdmaHigh = 0;
                u16 m_savedTransferMode = 0, m_savedClockControl = 0;
                u8 m_savedHostControl = 0;

                static constexpr uintptr_t AsidRegister = McPhysicalAddress + MC_SMMU_SDMMC1A_ASID;

            public:
                u32 lastStatus = 0;

                ~LiveSession()
                {
                    End();
                }

                LiveTestResult Begin(u32 excludedCores = 0)
                {
                    if (!GuestPause::StopPrimaryForHypervisor(excludedCores)) {
                        return LiveTestResult_CouldNotStop;
                    }
                    m_stopped = true;
                    m_stoppedAt = GetMicroSeconds();

                    const uintptr_t car = Car();
                    if ((reg::Read(car + CLK_RST_CONTROLLER_RST_DEVICES_L) & CarSdmmc1Bit) != 0 ||
                        (reg::Read(car + CLK_RST_CONTROLLER_CLK_OUT_ENB_L) & CarSdmmc1Bit) == 0) {
                        return LiveTestResult_ControllerOff;
                    }
                    m_sd = dd::QueryIoMapping(SdCommandProxy::RegistersPhysicalAddress, 0x200);

                    bool idle = false;
                    for (const u64 start = GetMicroSeconds(); !idle && GetMicroSeconds() - start < 20'000;) {
                        idle = (reg::Read(m_sd + SdPresentState) & (PresentCommandInhibit | PresentDataInhibit)) == 0 &&
                               reg::Read(m_sd + SdIntStatus) == 0;
                    }
                    if (!idle) {
                        return LiveTestResult_NotIdle;
                    }

                    const std::optional<u16> rca = SdCommandProxy::GetGuestRca();
                    if (!rca.has_value()) {
                        return LiveTestResult_NoRca;
                    }
                    m_rca = *rca;

                    const auto asid = sd_card_glue::AccessSecureRegister(AsidRegister);
                    if (!asid.has_value()) {
                        return LiveTestResult_SmmuAccess;
                    }
                    m_savedAsid = *asid;

                    m_savedSdma         = reg::Read(m_sd + SdSdmaAddress);
                    m_savedBlockSize    = reg::Read(m_sd + SdBlockSizeCount);
                    m_savedArgument     = reg::Read(m_sd + SdArgument);
                    m_savedTransferMode = *reinterpret_cast<volatile u16 *>(m_sd + SdTransferCommand);
                    m_savedHostControl  = *reinterpret_cast<volatile u8 *>(m_sd + SdHostControl);
                    m_savedStatusEnable = reg::Read(m_sd + SdIntStatusEnable);
                    m_savedSignalEnable = reg::Read(m_sd + SdIntSignalEnable);
                    m_savedAdmaLow      = reg::Read(m_sd + SdAdmaAddress);
                    m_savedAdmaHigh     = reg::Read(m_sd + SdAdmaAddress + 4);
                    m_savedClockControl = *reinterpret_cast<volatile u16 *>(m_sd + SdClockControl);
                    m_taken = true;

                    if (!sd_card_glue::AccessSecureRegister(AsidRegister, 0xFFFFFFFFu, 0).has_value() ||
                        sd_card_glue::AccessSecureRegister(AsidRegister).value_or(~0u) != 0) {
                        return LiveTestResult_SmmuAccess;
                    }
                    reg::Write(m_sd + SdIntSignalEnable, 0);
                    reg::Write(m_sd + SdIntStatusEnable, LiveStatusEnable);
                    if ((m_savedClockControl & SdClockEnable) == 0) {
                        *reinterpret_cast<volatile u16 *>(m_sd + SdClockControl) = m_savedClockControl | SdClockEnable;
                        WaitLiveMicroSeconds(10);
                    }

                    const std::optional<u32> state = GetCardState();
                    if (!state.has_value()) {
                        return LiveTestResult_CommandFailed;
                    }
                    return *state == CardStateTransfer ? LiveTestResult_Success : LiveTestResult_NotTransferState;
                }

                void End()
                {
                    if (m_taken) {
                        reg::Write(m_sd + SdIntStatus, 0xFFFFFFFFu);
                        reg::Write(m_sd + SdIntStatusEnable, m_savedStatusEnable);
                        reg::Write(m_sd + SdBlockSizeCount, m_savedBlockSize);
                        reg::Write(m_sd + SdArgument, m_savedArgument);
                        *reinterpret_cast<volatile u16 *>(m_sd + SdTransferCommand) = m_savedTransferMode;
                        *reinterpret_cast<volatile u8 *>(m_sd + SdHostControl) = m_savedHostControl;
                        reg::Write(m_sd + SdAdmaAddress, m_savedAdmaLow);
                        reg::Write(m_sd + SdAdmaAddress + 4, m_savedAdmaHigh);
                        reg::Write(m_sd + SdSdmaAddress, m_savedSdma);
                        reg::Write(m_sd + SdIntSignalEnable, m_savedSignalEnable);
                        if ((m_savedClockControl & SdClockEnable) == 0) {
                            WaitLiveMicroSeconds(10);
                            *reinterpret_cast<volatile u16 *>(m_sd + SdClockControl) = m_savedClockControl;
                        }
                        sd_card_glue::AccessSecureRegister(AsidRegister, 0xFFFFFFFFu, m_savedAsid);
                        m_taken = false;
                    }
                    if (m_stopped) {
                        GuestPause::ReleasePrimaryFromHypervisor();
                        m_stopped = false;
                    }
                }

                std::optional<u32> GetCardState()
                {
                    u32 response = 0;
                    if (!IssueLiveCommand(m_sd, MakeCommand(13, false, false), static_cast<u32>(m_rca) << 16, 0, &response, &lastStatus)) {
                        return std::nullopt;
                    }
                    return (response >> 9) & 0xF;
                }

                // count sectors (at most 65535) from/to buffer (physical, in the DMA window). Back in the transfer
                // state when it returns, a write included (the card programs it meanwhile).
                bool Transfer(u32 sector, u32 count, uintptr_t buffer, bool write)
                {
                    uintptr_t next = util::AlignDown(buffer + SdmaBoundary, SdmaBoundary);
                    reg::Write(m_sd + SdAdmaAddress, static_cast<u32>(buffer));
                    reg::Write(m_sd + SdAdmaAddress + 4, static_cast<u32>(static_cast<u64>(buffer) >> 32));
                    reg::Write(m_sd + SdBlockSizeCount, (count << 16) | (7u << 12) | SdCard::SectorSize);

                    u32 response = 0;
                    const u16 command = MakeCommand(write ? 25 : 18, false, true);
                    const u16 mode = LiveTransferMode | (write ? 0 : LiveReadDirection);
                    if (!IssueLiveCommand(m_sd, command, sector, mode, &response, &lastStatus) ||
                        !WaitLiveStatus(m_sd, IntTransferComplete, 2'000'000, &next, &lastStatus)) {
                        RecoverLive(m_sd);
                        return false;
                    }
                    reg::Write(m_sd + SdIntStatus, 0xFFFFFFFFu);

                    // The card programs what it got: busy (DAT0 low), then back in the transfer state
                    for (const u64 start = GetMicroSeconds(); GetMicroSeconds() - start < 1'000'000;) {
                        if ((reg::Read(m_sd + SdPresentState) & PresentDat0) == 0) {
                            continue;
                        }
                        const std::optional<u32> state = GetCardState();
                        if (state.has_value() && *state == CardStateTransfer) {
                            return true;
                        }
                    }
                    return false;
                }

                u64 GetStoppedMicroSeconds() const
                {
                    return GetMicroSeconds() - m_stoppedAt;
                }

                u16 GetRca() const
                {
                    return m_rca;
                }

                u32 GetSavedAsid() const
                {
                    return m_savedAsid;
                }
        };

        // The live write test's pattern for one sector of a swap file: this boot's nonce, the sector's index in the
        // file, then bytes that depend on both (work/thermo/check_swap_pattern.py computes the same)
        void FillPatternSector(volatile u8 *dst, u64 nonce, u32 fileSector)
        {
            for (size_t i = 0; i < 8; i++) {
                dst[i] = static_cast<u8>(nonce >> (8 * i));
                dst[8 + i] = static_cast<u8>(static_cast<u64>(fileSector) >> (8 * i));
            }
            for (size_t i = 16; i < SdCard::SectorSize; i++) {
                dst[i] = static_cast<u8>(fileSector * 7 + i + static_cast<u8>(nonce));
            }
        }

        // The swap file's header (its first sector) as the boot chain wrote it this boot, read into buffer: before
        // anything is written to the file's sectors
        LiveTestResult CheckSwapFileHeader(LiveSession &session, const HotSwapImageHeader &image, u32 role, uintptr_t buffer)
        {
            const auto swapFile = image.swapFiles[role];
            if (!session.Transfer(swapFile.sector, 1, buffer, false)) {
                return LiveTestResult_ReadFailed;
            }
            cpu::CleanInvalidateDataCacheRange(reinterpret_cast<const void *>(buffer), SdCard::SectorSize);
            const auto *header = reinterpret_cast<const volatile SwapFileHeader *>(buffer);
            if (header->magic != SwapFileHeader::Magic || header->role != role || header->nonce != image.swapNonce ||
                header->sectorCount != swapFile.sectorCount) {
                return LiveTestResult_SwapFileMismatch;
            }
            return LiveTestResult_Success;
        }

    }

    /*
        Reads the first 64MB of the card in 1MB transfers, with the card as Horizon has it (see LiveSession), and
        compares sector 0 with the self-test's. Read only. For config item 65104 (see hvisor_traps_smc.cpp).
    */
    u64 SdCard::RunLiveTest()
    {
        ENSURE(!g_session.active);
        const uintptr_t dmaWindow = GetDmaWindow();
        if (dmaWindow == 0) {
            return LiveTestResult_NoDmaWindow;
        }

        LiveSession session;
        u64 result = session.Begin();
        u32 done = 0, sector0Crc = 0;
        u64 readUs = 0;
        if (result == LiveTestResult_Success) {
            const uintptr_t buffer = GetDmaBufferAddress();
            MapIdentity(dmaWindow, bootInfo.dmaWindowSize);
            // No line of the buffer may be dirty (written back over what the controller writes), or stale
            cpu::CleanInvalidateDataCacheRange(reinterpret_cast<const void *>(buffer), LiveTransferSectors * SectorSize);
            const u64 readStart = GetMicroSeconds();
            for (; done < LiveTransfers; done++) {
                if (!session.Transfer(done * LiveTransferSectors, LiveTransferSectors, buffer, false)) {
                    result = LiveTestResult_ReadFailed;
                    break;
                }
                if (done == 0) {
                    cpu::CleanInvalidateDataCacheRange(reinterpret_cast<const void *>(buffer), SectorSize);
                    sector0Crc = Crc32(reinterpret_cast<const volatile u8 *>(buffer), SectorSize);
                }
            }
            readUs = GetMicroSeconds() - readStart;
            UnmapIdentity();
        }
        const u64 stoppedUs = session.GetStoppedMicroSeconds();
        session.End();

        const u64 rate = readUs != 0 ? done * 100ul * 1'000'000ul / readUs : 0; // hundredths of MB/s
        DEBUG(
            "EL2: SD live read test: result %lu, Horizon stopped %lu us, RCA 0x%04x, SDMMC1 ASID 0x%x, last status 0x%x; "
            "read %u MB in %lu us (%lu.%02lu MB/s), sector 0 CRC32 0x%08x (self-test: 0x%08x)\n",
            result, stoppedUs, session.GetRca(), session.GetSavedAsid(), session.lastStatus,
            done, readUs, rate / 100, rate % 100, sector0Crc, g_selfTestSector0Crc
        );
        return result;
    }

    /*
        Writes 64MB of a known pattern (FillPatternSector) into the booted instance's swap file, right after its header
        area, then reads it back and compares, with the card as Horizon has it (see LiveSession). Checks the file's
        header first: nothing is written anywhere else. For config item 65105 (see hvisor_traps_smc.cpp).
    */
    u64 SdCard::RunLiveWriteTest()
    {
        ENSURE(!g_session.active);
        const uintptr_t dmaWindow = GetDmaWindow();
        if (dmaWindow == 0) {
            return LiveTestResult_NoDmaWindow;
        }
        if (!HotSwap::IsAlternateImageAvailable()) {
            return LiveTestResult_NoSwapFile;
        }
        const HotSwapImageHeader &image = HotSwap::GetAlternateImageHeader();
        const auto swapFile = image.swapFiles[0];
        constexpr u32 headerAreaSectors = SwapFileHeader::SwapHeaderAreaSize / SectorSize;
        if (swapFile.sectorCount < headerAreaSectors + LiveTransfers * LiveTransferSectors) {
            return LiveTestResult_NoSwapFile;
        }

        LiveSession session;
        u64 result = session.Begin();
        u32 written = 0, verified = 0, mismatches = 0;
        u64 writeUs = 0, readUs = 0;
        if (result == LiveTestResult_Success) {
            const uintptr_t buffer = GetDmaBufferAddress();
            volatile u8 *data = reinterpret_cast<volatile u8 *>(buffer);
            MapIdentity(dmaWindow, bootInfo.dmaWindowSize);
            cpu::CleanInvalidateDataCacheRange(reinterpret_cast<const void *>(buffer), LiveTransferSectors * SectorSize);

            result = CheckSwapFileHeader(session, image, 0, buffer);

            const u64 writeStart = GetMicroSeconds();
            for (; result == LiveTestResult_Success && written < LiveTransfers; written++) {
                const u32 fileSector = headerAreaSectors + written * LiveTransferSectors;
                for (u32 i = 0; i < LiveTransferSectors; i++) {
                    FillPatternSector(data + i * SectorSize, image.swapNonce, fileSector + i);
                }
                cpu::CleanInvalidateDataCacheRange(reinterpret_cast<const void *>(buffer), LiveTransferSectors * SectorSize);
                if (!session.Transfer(swapFile.sector + fileSector, LiveTransferSectors, buffer, true)) {
                    result = LiveTestResult_WriteFailed;
                    break;
                }
            }
            writeUs = GetMicroSeconds() - writeStart;

            const u64 readStart = GetMicroSeconds();
            for (; result == LiveTestResult_Success && verified < written; verified++) {
                const u32 fileSector = headerAreaSectors + verified * LiveTransferSectors;
                for (u32 i = 0; i < LiveTransferSectors; i++) {
                    FillPatternSector(data + i * SectorSize, image.swapNonce, fileSector + i);
                }
                const u32 expected = Crc32(data, LiveTransferSectors * SectorSize);
                cpu::CleanInvalidateDataCacheRange(reinterpret_cast<const void *>(buffer), LiveTransferSectors * SectorSize);
                if (!session.Transfer(swapFile.sector + fileSector, LiveTransferSectors, buffer, false)) {
                    result = LiveTestResult_ReadFailed;
                    break;
                }
                cpu::CleanInvalidateDataCacheRange(reinterpret_cast<const void *>(buffer), LiveTransferSectors * SectorSize);
                if (Crc32(data, LiveTransferSectors * SectorSize) != expected) {
                    mismatches++;
                }
            }
            readUs = GetMicroSeconds() - readStart;
            if (result == LiveTestResult_Success && mismatches != 0) {
                result = LiveTestResult_VerifyFailed;
            }
            UnmapIdentity();
        }
        const u64 stoppedUs = session.GetStoppedMicroSeconds();
        session.End();

        const u64 writeRate = writeUs != 0 ? written * 100ul * 1'000'000ul / writeUs : 0;
        const u64 readRate = readUs != 0 ? verified * 100ul * 1'000'000ul / readUs : 0;
        DEBUG(
            "EL2: SD live write test: result %lu, Horizon stopped %lu us, swap file at sector %u (%u sectors), nonce 0x%lx, "
            "last status 0x%x; wrote %u MB in %lu us (%lu.%02lu MB/s), read back %u MB in %lu us (%lu.%02lu MB/s), %u MB differ\n",
            result, stoppedUs, swapFile.sector, swapFile.sectorCount, image.swapNonce, session.lastStatus,
            written, writeUs, writeRate / 100, writeRate % 100, verified, readUs, readRate / 100, readRate % 100, mismatches
        );
        return result;
    }

    /*
        Saves the primary guest's RAM, from its kernel's start up to what's set aside for us (at most maxBytes of it),
        into the booted instance's swap file, straight from RAM (the SD controller reads it), then reads it back and
        compares it with RAM, MB by MB. RAM at pa goes to the file's sector SwapHeaderAreaSize / 512 +
        (pa - 0x80000000) / 512. Horizon is stopped throughout (see LiveSession), its caches cleaned; devices
        aren't, and those writing to RAM (USB, audio...) make some MBs differ. For config items 65106 (256MB) and
        65107 (all of it), see hvisor_traps_smc.cpp.
    */
    u64 SdCard::RunRamSaveTest(u64 maxBytes)
    {
        // Below the kernel: secure carveouts (warmboot firmware, GPU), not the primary guest's to save
        constexpr uintptr_t RamStart = 0x80060000;
        constexpr u32 ChunkSectors = (16u << 20) / SectorSize;
        constexpr u32 VerifySectors = (1u << 20) / SectorSize;

        ENSURE(!g_session.active);
        const uintptr_t dmaWindow = GetDmaWindow();
        if (dmaWindow == 0) {
            return LiveTestResult_NoDmaWindow;
        }
        if (!HotSwap::IsAlternateImageAvailable()) {
            return LiveTestResult_NoSwapFile;
        }
        const HotSwapImageHeader &image = HotSwap::GetAlternateImageHeader();
        const auto swapFile = image.swapFiles[0];
        constexpr u32 headerAreaSectors = SwapFileHeader::SwapHeaderAreaSize / SectorSize;
        const uintptr_t ramEnd = RamStart + std::min<u64>(maxBytes, bootInfo.reservedMemoryAddress - RamStart);
        if (swapFile.sectorCount < headerAreaSectors + (ramEnd - DramStart) / SectorSize) {
            return LiveTestResult_NoSwapFile;
        }
        const auto fileSectorOf = [&](uintptr_t pa) { return swapFile.sector + headerAreaSectors + static_cast<u32>((pa - DramStart) / SectorSize); };

        LiveSession session;
        u64 result = session.Begin();
        u32 failedChunks = 0, mismatches = 0, firstFailedStatus = 0;
        uintptr_t firstFailedPa = 0, firstMismatchPa = 0;
        u64 saveUs = 0, verifyUs = 0;
        if (result == LiveTestResult_Success) {
            const uintptr_t buffer = GetDmaBufferAddress();
            // Cacheable, for the comparison to go at the speed of the card, not of uncached reads: the caches are
            // clean (see LiveSession), and the buffer's lines are dealt with around every transfer
            MapIdentity(DramStart, ramEnd - DramStart, true);
            MapIdentity(dmaWindow, bootInfo.dmaWindowSize, true);
            cpu::CleanInvalidateDataCacheRange(reinterpret_cast<const void *>(buffer), VerifySectors * SectorSize);
            result = CheckSwapFileHeader(session, image, 0, buffer);
        }

        if (result == LiveTestResult_Success) {
            const u64 saveStart = GetMicroSeconds();
            for (uintptr_t pa = RamStart; pa < ramEnd; pa += ChunkSectors * SectorSize) {
                const u32 count = static_cast<u32>(std::min<uintptr_t>(ChunkSectors * SectorSize, ramEnd - pa) / SectorSize);
                if (!session.Transfer(fileSectorOf(pa), count, pa, true) && failedChunks++ == 0) {
                    firstFailedPa = pa;
                    firstFailedStatus = session.lastStatus;
                }
            }
            saveUs = GetMicroSeconds() - saveStart;

            const uintptr_t buffer = GetDmaBufferAddress();
            const u64 verifyStart = GetMicroSeconds();
            for (uintptr_t pa = RamStart; pa < ramEnd; pa += VerifySectors * SectorSize) {
                const u32 count = static_cast<u32>(std::min<uintptr_t>(VerifySectors * SectorSize, ramEnd - pa) / SectorSize);
                if (!session.Transfer(fileSectorOf(pa), count, buffer, false)) {
                    result = LiveTestResult_ReadFailed;
                    break;
                }
                cpu::CleanInvalidateDataCacheRange(reinterpret_cast<const void *>(buffer), count * SectorSize);
                // Both cacheable (see above): plain loads, compared a word at a time
                const u64 *saved = reinterpret_cast<const u64 *>(buffer), *ram = reinterpret_cast<const u64 *>(pa);
                bool same = true;
                for (size_t i = 0; i < count * SectorSize / sizeof(u64) && same; i++) {
                    same = saved[i] == ram[i];
                }
                if (!same && mismatches++ == 0) {
                    firstMismatchPa = pa;
                }
            }
            verifyUs = GetMicroSeconds() - verifyStart;
        }
        if (result == LiveTestResult_Success && failedChunks != 0) {
            result = LiveTestResult_WriteFailed;
        }
        UnmapIdentity();
        const u64 stoppedUs = session.GetStoppedMicroSeconds();
        session.End();

        const u64 megabytes = (ramEnd - RamStart) >> 20;
        const u64 saveRate = saveUs != 0 ? megabytes * 100ul * 1'000'000ul / saveUs : 0;
        const u64 verifyRate = verifyUs != 0 ? megabytes * 100ul * 1'000'000ul / verifyUs : 0;
        DEBUG(
            "EL2: SD RAM save test: result %lu, Horizon stopped %lu us, RAM 0x%lx-0x%lx (%lu MB) to the swap file at sector %u; "
            "saved in %lu us (%lu.%02lu MB/s), %u 16MB chunks failed (first at 0x%lx, status 0x%x); verified in %lu us "
            "(%lu.%02lu MB/s), %u MB differ (first at 0x%lx)\n",
            result, stoppedUs, RamStart, ramEnd, megabytes, swapFile.sector, saveUs, saveRate / 100, saveRate % 100,
            failedChunks, firstFailedPa, firstFailedStatus, verifyUs, verifyRate / 100, verifyRate % 100, mismatches, firstMismatchPa
        );
        return result;
    }

    namespace {

        /*
            LZ4 block format compressor (https://github.com/lz4/lz4/blob/dev/doc/lz4_Block_format.md), the fast
            greedy one: a 4096-entry hash of 4-byte sequences, positions within the block (at most 64KB, so offsets
            always fit), skipping ahead faster the longer nothing matches. Returns the compressed size, 0 if it
            wouldn't fit in dstCapacity. table: 4096 entries, any content.
        */
        constexpr size_t Lz4HashLog = 12;
        constexpr size_t Lz4MaxBlock = 64 * 1024;

        inline u32 Lz4Read32(const u8 *p)
        {
            u32 v;
            std::memcpy(&v, p, sizeof(v));
            return v;
        }

        inline u32 Lz4Hash(u32 sequence)
        {
            return (sequence * 2654435761u) >> (32 - Lz4HashLog);
        }

        u8 *Lz4WriteLength(u8 *op, size_t length)
        {
            for (; length >= 255; length -= 255) {
                *op++ = 255;
            }
            *op++ = static_cast<u8>(length);
            return op;
        }

        size_t Lz4Compress(const u8 *src, size_t srcSize, u8 *dst, size_t dstCapacity, u16 *table)
        {
            const u8 *ip = src, *anchor = src;
            const u8 *const end = src + srcSize;
            const u8 *const matchLimit = end - 5;   // the last 5 bytes are always literals
            const u8 *const scanLimit = end - 12;   // no match starts in the last 12
            u8 *op = dst;
            u8 *const opEnd = dst + dstCapacity;

            std::memset(table, 0, sizeof(u16) << Lz4HashLog);
            if (srcSize >= 13) {
                ip++;
                u32 misses = 0;
                while (ip < scanLimit) {
                    const u32 sequence = Lz4Read32(ip);
                    const u32 h = Lz4Hash(sequence);
                    const u8 *ref = src + table[h];
                    table[h] = static_cast<u16>(ip - src);
                    if (ref >= ip || Lz4Read32(ref) != sequence) {
                        ip += 1 + (misses++ >> 6);
                        continue;
                    }
                    misses = 0;
                    while (ip > anchor && ref > src && ip[-1] == ref[-1]) {
                        ip--;
                        ref--;
                    }
                    // Eight bytes at a time: the first that differs is the lowest set byte of the XOR (little endian)
                    const u8 *mp = ip + 4, *rp = ref + 4;
                    bool differs = false;
                    while (mp + sizeof(u64) <= matchLimit) {
                        u64 a, b;
                        std::memcpy(&a, mp, sizeof(a));
                        std::memcpy(&b, rp, sizeof(b));
                        if (a != b) {
                            mp += __builtin_ctzll(a ^ b) / 8;
                            differs = true;
                            break;
                        }
                        mp += sizeof(u64);
                        rp += sizeof(u64);
                    }
                    while (!differs && mp < matchLimit && *mp == *rp) {
                        mp++;
                        rp++;
                    }
                    const size_t literals = ip - anchor, matchLength = mp - ip - 4;
                    if (op + 1 + literals / 255 + 1 + literals + 2 + matchLength / 255 + 1 > opEnd) {
                        return 0;
                    }
                    u8 *token = op++;
                    *token = static_cast<u8>(std::min<size_t>(literals, 15) << 4);
                    if (literals >= 15) {
                        op = Lz4WriteLength(op, literals - 15);
                    }
                    std::memcpy(op, anchor, literals);
                    op += literals;
                    const u16 offset = static_cast<u16>(ip - ref);
                    *op++ = static_cast<u8>(offset);
                    *op++ = static_cast<u8>(offset >> 8);
                    *token |= static_cast<u8>(std::min<size_t>(matchLength, 15));
                    if (matchLength >= 15) {
                        op = Lz4WriteLength(op, matchLength - 15);
                    }
                    ip = anchor = mp;
                }
            }
            const size_t literals = end - anchor;
            if (op + 1 + literals / 255 + 1 + literals > opEnd) {
                return 0;
            }
            u8 *token = op++;
            *token = static_cast<u8>(std::min<size_t>(literals, 15) << 4);
            if (literals >= 15) {
                op = Lz4WriteLength(op, literals - 15);
            }
            std::memcpy(op, anchor, literals);
            op += literals;
            return op - dst;
        }

        // Its working memory (cacheable)
        u16 g_lz4Table[1 << Lz4HashLog];

        // Every u64 of the page the same (zero, or a fill pattern)
        bool IsUniformPage(const u64 *page)
        {
            const u64 first = page[0];
            for (size_t i = 1; i < 0x1000 / sizeof(u64); i++) {
                if (page[i] != first) {
                    return false;
                }
            }
            return true;
        }

    }

    u64 SdCard::RunRamContentProbe()
    {
        constexpr uintptr_t RamStart = 0x80060000;
        constexpr size_t Lz4SampleBytes = 1ul << 30;
        ENSURE(!g_session.active);
        const uintptr_t dmaWindow = GetDmaWindow();
        if (dmaWindow == 0) {
            return LiveTestResult_NoDmaWindow;
        }
        const uintptr_t ramEnd = bootInfo.reservedMemoryAddress;
        if (!GuestPause::StopPrimaryForHypervisor(0)) {
            return LiveTestResult_CouldNotStop;
        }
        MapIdentity(DramStart, ramEnd - DramStart, true);
        MapIdentity(dmaWindow, bootInfo.dmaWindowSize, true);
        u8 *const out = reinterpret_cast<u8 *>(GetDmaBufferAddress());
        u16 *const table = g_lz4Table;

        // Pages: zero, uniform (one u64 repeated, zero included); 64KB blocks and 4MB chunks all zero
        u64 t = GetMicroSeconds();
        u64 pages = 0, zeroPages = 0, uniformPages = 0, zeroBlocks = 0, blocks = 0, zeroChunks = 0, chunks = 0;
        u64 firstPattern = 0, patternPages = 0;
        bool chunkZero = true, blockZero = true;
        for (uintptr_t pa = RamStart; pa + 0x1000 <= ramEnd; pa += 0x1000) {
            const u64 *page = reinterpret_cast<const u64 *>(pa);
            const bool uniform = IsUniformPage(page);
            const bool zero = uniform && page[0] == 0;
            pages++;
            zeroPages += zero;
            uniformPages += uniform;
            if (uniform && !zero) {
                if (patternPages == 0) {
                    firstPattern = page[0];
                }
                patternPages += page[0] == firstPattern;
            }
            blockZero &= zero;
            chunkZero &= zero;
            if (((pa + 0x1000) & 0xFFFF) == 0) {
                blocks++;
                zeroBlocks += blockZero;
                blockZero = true;
            }
            if (((pa + 0x1000) & 0x3FFFFF) == 0) {
                chunks++;
                zeroChunks += chunkZero;
                chunkZero = true;
            }
        }
        const u64 scanUs = GetMicroSeconds() - t;

        // LZ4 over the first Lz4SampleBytes of what isn't zero, 64KB at a time (the zero pages in a block go with it)
        t = GetMicroSeconds();
        u64 lz4In = 0, lz4Out = 0, lz4Incompressible = 0;
        for (uintptr_t pa = util::AlignUp(RamStart, Lz4MaxBlock); pa + Lz4MaxBlock <= ramEnd && lz4In < Lz4SampleBytes; pa += Lz4MaxBlock) {
            const u8 *block = reinterpret_cast<const u8 *>(pa);
            bool zero = true;
            for (size_t i = 0; i < Lz4MaxBlock && zero; i += 0x1000) {
                zero = IsUniformPage(reinterpret_cast<const u64 *>(block + i)) && *reinterpret_cast<const u64 *>(block + i) == 0;
            }
            if (zero) {
                continue;
            }
            const size_t size = Lz4Compress(block, Lz4MaxBlock, out, Lz4MaxBlock, table);
            lz4In += Lz4MaxBlock;
            lz4Out += size != 0 ? size : Lz4MaxBlock;
            lz4Incompressible += size == 0;
        }
        const u64 lz4Us = GetMicroSeconds() - t;

        UnmapIdentity();
        GuestPause::ReleasePrimaryFromHypervisor();

        DEBUG("EL2: RAM probe: %lu MB, scanned in %lu ms: zero pages %lu of %lu (%lu MB), uniform %lu, pattern 0x%lx x%lu\n",
              (ramEnd - RamStart) >> 20, scanUs / 1000, zeroPages, pages, (zeroPages * 0x1000) >> 20, uniformPages, firstPattern, patternPages);
        DEBUG("EL2: RAM probe: zero 64KB blocks %lu of %lu, zero 4MB chunks %lu of %lu\n", zeroBlocks, blocks, zeroChunks, chunks);
        DEBUG("EL2: RAM probe: LZ4 on %lu MB of nonzero 64KB blocks: %lu MB out (%lu%%), %lu incompressible, %lu ms (%lu MB/s)\n",
              lz4In >> 20, lz4Out >> 20, lz4In != 0 ? lz4Out * 100 / lz4In : 0, lz4Incompressible, lz4Us / 1000,
              lz4Us != 0 ? (lz4In >> 20) * 1'000'000 / lz4Us : 0);
        return LiveTestResult_Success;
    }

    namespace {

        // How far the sleep entry test goes (SleepEntryTestStage; kept across deep sleep): off until asked for
        u32 g_sleepEntryTestStage;

        /*
            The end of our log, as text (NUL-padded), into the booted instance's swap file, its sectors 1 on (its own
            area: the header, in sector 0, matched): if the console hangs further on, the card can be read on a computer.
        */
        // See SdCard::MarkLogSaveStart
        constinit u64 g_logSaveStart = 0;

        // The end of our log (since MarkLogSaveStart at the earliest) into buffer, NUL-padded to SavedLogSize
        void FillSavedLog(uintptr_t buffer)
        {
            const u64 written = DebugLogGetWrittenSize();
            const u64 tail = written > SavedLogSize - DebugLogChunkSize ? util::AlignUp(written - (SavedLogSize - DebugLogChunkSize), DebugLogChunkSize) : 0;
            const u64 first = std::max(tail, util::AlignDown(g_logSaveStart, DebugLogChunkSize));
            volatile u64 *dst = reinterpret_cast<volatile u64 *>(buffer);
            size_t i = 0;
            for (u64 position = first; position < written && i < SavedLogSize / sizeof(u64); position += DebugLogChunkSize) {
                dst[i++] = DebugLogReadChunk(position / DebugLogChunkSize).value_or(0);
            }
            for (; i < SavedLogSize / sizeof(u64); i++) {
                dst[i] = 0;
            }
        }

        Result SaveLogToSwapFile(u32 swapFileSector, uintptr_t buffer)
        {
            FillSavedLog(buffer);
            R_RETURN(SdCard::Write(swapFileSector + 1, SavedLogSize / SdCard::SectorSize, buffer));
        }

        /*
            The RAM round trip (SleepEntryTestStage_RoundTrip*): the primary guest's RAM from its kernel's start up to
            what's set aside for us (at most maxBytes of it) goes into the booted instance's swap file (as
            RunRamSaveTest lays it out), gets overwritten with a pattern, comes back from the file, and has to match
            what it was (a checksum per 16MB, taken before). RAM is only overwritten once all of it is saved.
        */
        constexpr uintptr_t GuestRamStart = 0x80060000; // below: secure carveouts (warmboot firmware...), not Horizon's
        constexpr size_t RoundTripChunkSize = 16 << 20;
        constexpr size_t MaxRoundTripChunks = 4096 / 16;
        u64 g_roundTripChecksums[MaxRoundTripChunks];

        uintptr_t GetRoundTripEnd(u64 maxBytes)
        {
            return GuestRamStart + std::min<u64>(maxBytes, bootInfo.reservedMemoryAddress - GuestRamStart);
        }

        // Cacheable reads (see RunRamRoundTrip), two sums: one of the words, one of the running sums (order matters)
        u64 ChecksumRam(uintptr_t pa, size_t size)
        {
            const u64 *words = reinterpret_cast<const u64 *>(pa);
            u64 sum = 0, sumOfSums = 0;
            for (size_t i = 0; i < size / sizeof(u64); i++) {
                sum += words[i];
                sumOfSums += sum;
            }
            return sum ^ (sumOfSums << 32 | sumOfSums >> 32);
        }

        // In a sleep entry test session, the card woken up, the swap file's header checked, RAM up to the end mapped
        // cacheable. Under the watchdog, rearmed for every chunk. Returns whether RAM ends up as it was.
        bool RunRamRoundTrip(u32 swapFileSector, u32 swapFileSectorCount, u64 maxBytes)
        {
            constexpr u32 headerAreaSectors = SwapFileHeader::SwapHeaderAreaSize / SdCard::SectorSize;
            const uintptr_t ramEnd = GetRoundTripEnd(maxBytes);
            const size_t chunks = util::DivideUp(ramEnd - GuestRamStart, RoundTripChunkSize);
            if (swapFileSectorCount < headerAreaSectors + (ramEnd - DramStart) / SdCard::SectorSize || chunks > MaxRoundTripChunks) {
                DEBUG("EL2: SD RAM round trip: the swap file is too small for RAM up to 0x%lx\n", ramEnd);
                return true;
            }
            const auto fileSectorOf = [&](uintptr_t pa) { return swapFileSector + headerAreaSectors + static_cast<u32>((pa - DramStart) / SdCard::SectorSize); };
            const auto chunkSize = [&](size_t chunk) { return std::min<size_t>(RoundTripChunkSize, ramEnd - (GuestRamStart + chunk * RoundTripChunkSize)); };

            // Horizon's last dirty lines (this core's caches and the L2; the other cores are off) into RAM first
            cpu::CleanInvalidateAllDataCaches();

            u64 t = GetMicroSeconds();
            for (size_t c = 0; c < chunks; c++) {
                g_roundTripChecksums[c] = ChecksumRam(GuestRamStart + c * RoundTripChunkSize, chunkSize(c));
            }
            const u64 checksumUs = GetMicroSeconds() - t;

            t = GetMicroSeconds();
            Result result = ResultSuccess();
            size_t saved = 0;
            for (; saved < chunks && R_SUCCEEDED(result); saved++) {
                SetWatchdog(5);
                const uintptr_t pa = GuestRamStart + saved * RoundTripChunkSize;
                result = SdCard::Write(fileSectorOf(pa), static_cast<u32>(chunkSize(saved) / SdCard::SectorSize), pa);
            }
            const u64 saveUs = GetMicroSeconds() - t;
            const u64 megabytes = (ramEnd - GuestRamStart) >> 20;
            DEBUG(
                "EL2: SD RAM round trip: 0x%lx-0x%lx (%lu MB): checksums in %lu us; saved in %lu us (%lu MB/s): 0x%x\n",
                GuestRamStart, ramEnd, megabytes, checksumUs, saveUs, saveUs != 0 ? megabytes * 1'000'000ul / saveUs : 0,
                result.GetValue()
            );
            if (R_FAILED(result)) {
                DEBUG("EL2: SD RAM round trip: saving chunk %lu failed, RAM left alone\n", saved - 1);
                return true;
            }

            // Overwritten: every word with its own address, scrambled; then out of the caches, for the card to write
            t = GetMicroSeconds();
            for (size_t c = 0; c < chunks; c++) {
                SetWatchdog(5);
                u64 *words = reinterpret_cast<u64 *>(GuestRamStart + c * RoundTripChunkSize);
                for (size_t i = 0; i < chunkSize(c) / sizeof(u64); i++) {
                    words[i] = reinterpret_cast<uintptr_t>(&words[i]) ^ 0x5A5AA5A5DEADBEEFul;
                }
            }
            cpu::CleanInvalidateAllDataCaches();
            const u64 scrambleUs = GetMicroSeconds() - t;

            // Back from the card, a failed chunk tried once more
            t = GetMicroSeconds();
            size_t failed = 0;
            for (size_t c = 0; c < chunks; c++) {
                SetWatchdog(5);
                const uintptr_t pa = GuestRamStart + c * RoundTripChunkSize;
                const u32 count = static_cast<u32>(chunkSize(c) / SdCard::SectorSize);
                if (R_FAILED(SdCard::Read(fileSectorOf(pa), count, pa)) && R_FAILED(SdCard::Read(fileSectorOf(pa), count, pa))) {
                    failed++;
                }
            }
            const u64 restoreUs = GetMicroSeconds() - t;
            // Lines the core may have fetched meanwhile (speculatively) are stale
            cpu::CleanInvalidateAllDataCaches();

            size_t mismatches = 0, firstMismatch = 0;
            for (size_t c = 0; c < chunks; c++) {
                if (ChecksumRam(GuestRamStart + c * RoundTripChunkSize, chunkSize(c)) != g_roundTripChecksums[c] && mismatches++ == 0) {
                    firstMismatch = c;
                }
            }
            DEBUG(
                "EL2: SD RAM round trip: overwritten in %lu us; restored in %lu us (%lu MB/s), %lu chunks failed; "
                "%lu of %lu 16MB chunks differ (first at 0x%lx)\n",
                scrambleUs, restoreUs, restoreUs != 0 ? megabytes * 1'000'000ul / restoreUs : 0, failed, mismatches, chunks,
                mismatches != 0 ? GuestRamStart + firstMismatch * RoundTripChunkSize : 0
            );
            return mismatches == 0;
        }

        /*
            Hot swap (see SdCard::SwapRam): an instance's RAM image, in 64KB blocks from GuestRamStart, each
            LZ4-compressed (raw when that isn't smaller, nothing when it's all zeroes or free in its kernel), kept in the
            stash (see BootInfo::stashSize):
                - the two instances' indexes (SwapIndexBytes each: each block's size, 0 for zeroes, SwapBlockSize for raw,
                  SwapFreeBlock for free ones, left as they are when it comes back);
                - a scratch block;
                - the free map (StashFreeMapBytes: a bit per block, from the kernel's report, see SwapRam);
                - the ring (StashRingOffset on): the images' blocks, in order, none wrapping around its end (one that
                  wouldn't fit before it starts at its start instead, see RingPlace).
            The conveyor (see RunConveyor) swaps two instances in place, block by block: the one going to sleep's block
            compressed into the ring, then the other's decompressed from it over the same RAM, its room in the ring free
            for the next ones. What no longer fits in the ring goes to the instance's swap file on the card instead, as
            one stream from the start of its RAM area, staged in the DMA window (the only memory of ours the card
            controller reaches):
                - DmaWriteStagingOffset: StagingSize of stream on its way to the card, and room for one more block;
                - DmaReadStagingOffset: as much on its way from it.
        */
        constexpr size_t SwapBlockSize = Lz4MaxBlock;
        constexpr size_t SwapMaxBlocks = 65536;                    // 4GB
        constexpr size_t SwapIndexBytes = SwapMaxBlocks * sizeof(u32);
        constexpr size_t StashScratchOffset = 2 * SwapIndexBytes;
        constexpr size_t StashFreeMapOffset = StashScratchOffset + SwapBlockSize;
        constexpr size_t StashFreeMapBytes = SwapMaxBlocks / BITSIZEOF(u64) * sizeof(u64);
        constexpr size_t StashRingOffset = StashFreeMapOffset + SwapBlockSize;
        static_assert(StashFreeMapBytes <= SwapBlockSize);
        constexpr u32 SwapFreeBlock = 0xFFFFFFFFu;
        constexpr size_t StagingSize = 2 << 20;
        constexpr size_t StagingRoom = StagingSize + SwapBlockSize + 2 * SdCard::SectorSize;
        constexpr size_t DmaWriteStagingOffset = 512 * 1024;
        constexpr size_t DmaReadStagingOffset = DmaWriteStagingOffset + (StagingRoom + 0xFFFF) / 0x10000 * 0x10000;

        /*
            The 1GB the DMA window is in (with the top of the guest's RAM) is identity-mapped uncacheable for the card
            driver; the CPU's compression and decompression go through a cacheable view of it instead (SwapRam maps
            it), the stream's staging cleaned to memory before the card reads it and invalidated after it writes it.
        */
        constexpr uintptr_t CachedViewVa = 0x4000000000ul;
        uintptr_t g_cachedViewPa;  // the 1GB block mapped there, 0 if none

        template<typename T = u8>
        T *CpuView(uintptr_t pa)
        {
            if (g_cachedViewPa != 0 && (pa >> 30) == (g_cachedViewPa >> 30)) {
                return reinterpret_cast<T *>(CachedViewVa + (pa & 0x3FFFFFFFul));
            }
            return reinterpret_cast<T *>(pa);
        }

        bool IsZero(uintptr_t pa, size_t size)
        {
            const u64 *words = CpuView<const u64>(pa);
            for (size_t i = 0; i < size / sizeof(u64); i += 8) {
                if ((words[i] | words[i + 1] | words[i + 2] | words[i + 3] | words[i + 4] | words[i + 5] | words[i + 6] | words[i + 7]) != 0) {
                    return false;
                }
            }
            return true;
        }

        // LZ4 block format decompressor; false unless it makes exactly dstSize bytes from exactly srcSize
        bool Lz4Decompress(const u8 *src, size_t srcSize, u8 *dst, size_t dstSize)
        {
            const u8 *ip = src;
            const u8 *const ipEnd = src + srcSize;
            u8 *op = dst;
            u8 *const opEnd = dst + dstSize;
            const auto readLength = [&](size_t &length) {
                u8 b;
                do {
                    if (ip >= ipEnd) {
                        return false;
                    }
                    b = *ip++;
                    length += b;
                } while (b == 255);
                return true;
            };

            while (ip < ipEnd) {
                const u8 token = *ip++;
                size_t literals = token >> 4;
                if (literals == 15 && !readLength(literals)) {
                    return false;
                }
                if (literals > static_cast<size_t>(ipEnd - ip) || literals > static_cast<size_t>(opEnd - op)) {
                    return false;
                }
                std::memcpy(op, ip, literals);
                op += literals;
                ip += literals;
                if (ip == ipEnd) {
                    break;
                }
                if (ipEnd - ip < 2) {
                    return false;
                }
                const size_t offset = ip[0] | (ip[1] << 8);
                ip += 2;
                size_t matchLength = token & 15;
                if (matchLength == 15 && !readLength(matchLength)) {
                    return false;
                }
                matchLength += 4;
                if (offset == 0 || offset > static_cast<size_t>(op - dst) || matchLength > static_cast<size_t>(opEnd - op)) {
                    return false;
                }
                const u8 *match = op - offset;
                size_t i = 0;
                if (offset >= sizeof(u64)) {
                    for (; i + sizeof(u64) <= matchLength; i += sizeof(u64)) {
                        std::memcpy(op + i, match + i, sizeof(u64));
                    }
                }
                for (; i < matchLength; i++) {
                    op[i] = match[i];
                }
                op += matchLength;
            }
            return op == opEnd;
        }

        // Defined with the status screen below: the transfer's progress, on it (at most a few times a second)
        void ShowTransferProgress(bool save, u32 role, size_t megabytesDone, size_t megabytesTotal, u64 startUs);

        // An instance's image in the stash (see above): its blocks' room in the ring (logical offsets, which only ever
        // grow; padding included), and from which block on its blocks are in its swap file instead, how many bytes
        struct StashImage {
            bool valid;
            u64 ringStart, ringEnd;
            size_t firstCardBlock;
            u64 cardBytes;
        };
        StashImage g_stashImages[2];
        // The ring's room in use, [g_ringHead, g_ringTail) (logical offsets: modulo its size)
        u64 g_ringHead, g_ringTail;

        uintptr_t StashAddress()
        {
            return bootInfo.reservedMemoryAddress + bootInfo.requiredMemorySize +
                   (bootInfo.numGuests - 1) * bootInfo.secondaryGuestMemorySize + bootInfo.alternateAreaSize;
        }

        size_t RingSize()
        {
            return bootInfo.stashSize > StashRingOffset ? util::AlignDown(bootInfo.stashSize - StashRingOffset, SwapBlockSize) : 0;
        }

        // Where a block of that size goes at that position: there, or at the ring's start if it would wrap
        u64 RingPlace(u64 position, size_t size, size_t ringSize)
        {
            const size_t offset = position % ringSize;
            return offset + size > ringSize ? position + (ringSize - offset) : position;
        }

        // An image no longer needed: its room back, if at either end of what's in use (it's only ever the oldest or
        // the newest one)
        void DropStashImage(StashImage &image)
        {
            if (image.valid) {
                if (image.ringStart == g_ringHead) {
                    g_ringHead = image.ringEnd;
                } else if (image.ringEnd == g_ringTail) {
                    g_ringTail = image.ringStart;
                }
                image.valid = false;
            }
            if (!g_stashImages[0].valid && !g_stashImages[1].valid) {
                g_ringHead = g_ringTail = 0;
            }
        }

        struct ConveyorStats {
            u64 savedRing, savedCard, restoredRing, restoredCard, freeBlocks;
        };

        /*
            In a session from scratch, RAM mapped cacheable (see CpuView): saveRole's image from RAM into the stash and
            restoreRole's (in it) back into RAM, block by block (see above); either may be absent, they can't be the
            same. With freeMap (a bit per block), saveRole's blocks set there are left out. A failure with restoreRole
            leaves RAM part one, part the other.
        */
        Result RunConveyor(std::optional<u32> saveRole, std::optional<u32> restoreRole, uintptr_t ramEnd, const u64 *freeMap, ConveyorStats &stats)
        {
            ENSURE(!saveRole.has_value() || !restoreRole.has_value() || *saveRole != *restoreRole);
            const HotSwapImageHeader &header = HotSwap::GetAlternateImageHeader();
            constexpr u32 headerAreaSectors = SwapFileHeader::SwapHeaderAreaSize / SdCard::SectorSize;
            const uintptr_t stash = StashAddress();
            const size_t ringSize = RingSize();
            u8 *const ring = CpuView(stash + StashRingOffset);
            u8 *const scratch = CpuView(stash + StashScratchOffset);
            const uintptr_t writeStagingPa = SdCard::GetDmaBufferAddress() + DmaWriteStagingOffset;
            const uintptr_t readStagingPa = SdCard::GetDmaBufferAddress() + DmaReadStagingOffset;
            u8 *const writeStaging = CpuView(writeStagingPa);
            u8 *const readStaging = CpuView(readStagingPa);
            const size_t blocks = (ramEnd - GuestRamStart) / SwapBlockSize;
            const size_t megabytesTotal = (ramEnd - GuestRamStart) >> 20;
            const u64 startUs = GetMicroSeconds();
            stats = {};

            // The one going to sleep: into the ring after what's there (anything of its own there is stale), then
            // into its swap file once the ring is full
            StashImage *out = nullptr;
            u32 *outIndex = nullptr;
            u32 outSector = 0;
            size_t fill = 0;
            if (saveRole.has_value()) {
                out = &g_stashImages[*saveRole];
                DropStashImage(*out);
                *out = { .valid = false, .ringStart = g_ringTail, .ringEnd = g_ringTail, .firstCardBlock = blocks, .cardBytes = 0 };
                outIndex = CpuView<u32>(stash + *saveRole * SwapIndexBytes);
                outSector = header.swapFiles[*saveRole].sector + headerAreaSectors;
            }
            const auto flush = [&](size_t bytes) -> Result {
                cpu::CleanInvalidateDataCacheRange(writeStaging, bytes);
                Result result = SdCard::Write(outSector, static_cast<u32>(bytes / SdCard::SectorSize), writeStagingPa);
                if (R_FAILED(result)) {
                    result = SdCard::Write(outSector, static_cast<u32>(bytes / SdCard::SectorSize), writeStagingPa);
                }
                R_TRY(result);
                outSector += bytes / SdCard::SectorSize;
                std::memmove(writeStaging, writeStaging + bytes, fill - bytes);
                fill -= bytes;
                R_SUCCEED();
            };

            // The one coming back: its room in the ring free as it goes if it's the oldest image there; what's in its
            // swap file read StagingSize at a time behind what's left of it, which is moved down first so that the
            // read lands sector-aligned
            StashImage *in = nullptr;
            const u32 *inIndex = nullptr;
            u64 inPosition = 0;
            bool inAtHead = false;
            u32 inSector = 0, inFileEnd = 0;
            size_t start = 0, end = 0;
            if (restoreRole.has_value()) {
                in = &g_stashImages[*restoreRole];
                inIndex = CpuView<const u32>(stash + *restoreRole * SwapIndexBytes);
                inPosition = in->ringStart;
                inAtHead = in->ringStart == g_ringHead;
                inSector = header.swapFiles[*restoreRole].sector + headerAreaSectors;
                inFileEnd = header.swapFiles[*restoreRole].sector + header.swapFiles[*restoreRole].sectorCount;
            }
            // What the card writes, read through the cacheable view: no line of it in the caches before (none evicted
            // over it meanwhile) nor after (none stale)
            const auto read = [&](u32 count, uintptr_t pa) -> Result {
                cpu::CleanInvalidateDataCacheRange(CpuView(pa), count * SdCard::SectorSize);
                Result result = SdCard::Read(inSector, count, pa);
                if (R_FAILED(result)) {
                    result = SdCard::Read(inSector, count, pa);
                }
                cpu::CleanInvalidateDataCacheRange(CpuView(pa), count * SdCard::SectorSize);
                R_TRY(result);
                inSector += count;
                R_SUCCEED();
            };
            DEBUG(
                "EL2: RAM swap: conveyor: RAM 0x%lx-0x%lx, stash 0x%lx, ring 0x%lx bytes (0x%lx-0x%lx in use)\n",
                GuestRamStart, ramEnd, stash, ringSize, g_ringHead, g_ringTail
            );

            for (size_t b = 0; b < blocks; b++) {
                SetWatchdog(10);
                // Development aid: how far it got, on the card, should it never finish
                if (b % 4096 == 0) {
                    DEBUG("EL2: RAM swap: conveyor at block %lu of %lu, ring tail 0x%lx, in at 0x%lx\n", b, blocks, g_ringTail, inPosition);
                    static_cast<void>(SaveLogToSwapFile(header.swapFiles[0].sector, SdCard::GetDmaBufferAddress()));
                }
                const uintptr_t pa = GuestRamStart + b * SwapBlockSize;
                u8 *const ram = CpuView(pa);

                // Out, compressed first: where it goes in the ring if a block of any size fits there (the ring's free
                // room, past what's left of the other's), else into the scratch block
                size_t outSize = 0;
                u8 *outData = nullptr;
                if (out != nullptr) {
                    if (freeMap != nullptr && ((freeMap[b / BITSIZEOF(u64)] >> (b % BITSIZEOF(u64))) & 1) != 0) {
                        outIndex[b] = SwapFreeBlock;
                        stats.freeBlocks++;
                    } else {
                        if (!IsZero(pa, SwapBlockSize)) {
                            const u64 head = inAtHead ? inPosition : g_ringHead;
                            const u64 place = RingPlace(g_ringTail, SwapBlockSize, ringSize);
                            const bool inRing = out->firstCardBlock == blocks && place + SwapBlockSize - head <= ringSize;
                            outData = inRing ? ring + place % ringSize : scratch;
                            outSize = Lz4Compress(ram, SwapBlockSize, outData, SwapBlockSize - 1, g_lz4Table);
                            if (outSize == 0) {
                                std::memcpy(outData, ram, SwapBlockSize);
                                outSize = SwapBlockSize;
                            }
                        }
                        outIndex[b] = static_cast<u32>(outSize);
                    }
                }

                // In, over it
                if (in != nullptr) {
                    const size_t size = inIndex[b];
                    if (size == SwapFreeBlock) {
                        // Free in its kernel: whatever is there will do
                    } else if (size == 0) {
                        std::memset(ram, 0, SwapBlockSize);
                    } else {
                        if (size > SwapBlockSize) {
                            return sdmmc::ResultNotImplemented();
                        }
                        const u8 *src;
                        if (b < in->firstCardBlock) {
                            inPosition = RingPlace(inPosition, size, ringSize);
                            src = ring + inPosition % ringSize;
                            inPosition += size;
                            stats.restoredRing += size;
                        } else {
                            if (end - start < size) {
                                const size_t left = end - start;
                                const size_t base = util::AlignUp(left, SdCard::SectorSize) - left;
                                std::memmove(readStaging + base, readStaging + start, left);
                                start = base;
                                end = base + left;
                                const u32 count = static_cast<u32>(std::min<size_t>(StagingSize / SdCard::SectorSize, inFileEnd - inSector));
                                R_TRY(read(count, readStagingPa + end));
                                end += count * SdCard::SectorSize;
                                if (end - start < size) {
                                    return sdmmc::ResultNotImplemented();
                                }
                            }
                            src = readStaging + start;
                            start += size;
                            stats.restoredCard += size;
                        }
                        if (size == SwapBlockSize) {
                            std::memcpy(ram, src, SwapBlockSize);
                        } else if (!Lz4Decompress(src, size, ram, SwapBlockSize)) {
                            DEBUG("EL2: RAM swap: block %lu (0x%lx) doesn't decompress\n", b, pa);
                            return sdmmc::ResultNotImplemented();
                        }
                    }
                }

                // Out, into the ring (with the room the other's block just left) or, once it doesn't fit, to the card
                if (outSize != 0) {
                    if (out->firstCardBlock == blocks) {
                        const u64 head = inAtHead ? inPosition : g_ringHead;
                        const u64 place = RingPlace(g_ringTail, outSize, ringSize);
                        if (place + outSize - head <= ringSize) {
                            if (outData != ring + place % ringSize) {
                                std::memmove(ring + place % ringSize, outData, outSize);
                            }
                            g_ringTail = place + outSize;
                            stats.savedRing += outSize;
                        } else {
                            out->firstCardBlock = b;
                        }
                    }
                    if (b >= out->firstCardBlock) {
                        std::memcpy(writeStaging + fill, outData, outSize);
                        fill += outSize;
                        stats.savedCard += outSize;
                        if (fill >= StagingSize) {
                            R_TRY(flush(util::AlignDown(fill, SdCard::SectorSize)));
                        }
                    }
                }

                if (b % 256 == 0) {
                    ShowTransferProgress(out != nullptr, saveRole.value_or(restoreRole.value_or(0)), (b * SwapBlockSize) >> 20, megabytesTotal, startUs);
                }
            }

            if (out != nullptr) {
                if (fill != 0) {
                    std::memset(writeStaging + fill, 0, util::AlignUp(fill, SdCard::SectorSize) - fill);
                    fill = util::AlignUp(fill, SdCard::SectorSize);
                    R_TRY(flush(fill));
                }
                out->ringEnd = g_ringTail;
                out->cardBytes = stats.savedCard;
                out->valid = true;
            }
            if (in != nullptr) {
                DropStashImage(*in);
            }
            R_SUCCEED();
        }

    }

    /*
        Hot swap's status screen, while the RAM swap keeps the console black for a minute or more: the display brought
        up the way fusee does it on coldboot (fusee_display.cpp: panel power, PLLD, DSI, the panel's own commands, the
        display controller showing a framebuffer of ours, the backlight), text drawn into it with fusee's font, then
        everything put back the way Horizon's sleep left it (off: its wake brings the display up itself). The
        framebuffer is at the top of the other instance's area (past its image), which only we use; the display
        controller reaches it bypassing the SMMU. Erista, non-Aula only (this console). In a SwapRam session, I2C5 up.
    */
    namespace status_screen {

        constexpr bool Enabled = false;

        namespace {

            #include "../../../../fusee/program/source/fusee_display_config.inc"
            #include "../../../../fusee/program/source/fusee_font.inc"

            constexpr uintptr_t Disp1PhysicalAddress    = 0x54200000;
            constexpr uintptr_t DsiPhysicalAddress      = 0x54300000;
            constexpr uintptr_t MipiCalPhysicalAddress  = 0x700E3000;
            constexpr uintptr_t PwmPhysicalAddress      = 0x7000A000;
            constexpr size_t GpioPort3Cnf0 = 0x200, GpioPort3Oe0 = 0x210, GpioPort3Out0 = 0x220;
            constexpr size_t GpioPort6Cnf1 = 0x504, GpioPort6Oe1 = 0x514, GpioPort6Out1 = 0x524;
            constexpr u32 PmicLdo0Cfg = 0x23;
            constexpr u32 HotResetDc = BIT(2) | BIT(3);
            constexpr uintptr_t DcAsidRegisters[] = {
                McPhysicalAddress + MC_SMMU_DC_ASID, McPhysicalAddress + MC_SMMU_DCB_ASID, McPhysicalAddress + MC_SMMU_DC1_ASID,
            };
            constexpr uintptr_t PinmuxPads[] = {
                PINMUX_AUX_NFC_EN, PINMUX_AUX_NFC_INT, PINMUX_AUX_LCD_BL_PWM, PINMUX_AUX_LCD_BL_EN, PINMUX_AUX_LCD_RST,
            };
            constexpr size_t GpioRegisters[] = {GpioPort3Cnf0, GpioPort3Oe0, GpioPort3Out0, GpioPort6Cnf1, GpioPort6Oe1, GpioPort6Out1};
            constexpr uintptr_t CarRegisters[] = {
                CLK_RST_CONTROLLER_CLK_SOURCE_DISP1, CLK_RST_CONTROLLER_PLLD_BASE, CLK_RST_CONTROLLER_PLLD_MISC1,
                CLK_RST_CONTROLLER_PLLD_MISC, CLK_RST_CONTROLLER_CLK_SOURCE_UART_FST_MIPI_CAL,
                CLK_RST_CONTROLLER_CLK_SOURCE_DSIA_LP, CLK_RST_CONTROLLER_CLK_SOURCE_PWM,
            };

            // The panel is mounted sideways: a framebuffer line per screen column (as the screen log draws)
            constexpr size_t FrameBufferWidth = 1280, FrameBufferStride = 768, ScreenHeight = 720;
            constexpr size_t FrameBufferBytes = FrameBufferWidth * FrameBufferStride * sizeof(u32);
            constexpr size_t Scale = 3, CharWidth = FontWidth * Scale, CharHeight = FontHeight * Scale;
            constexpr size_t Columns = FrameBufferWidth / CharWidth, Rows = ScreenHeight / CharHeight;

            struct Saved {
                u32 pinmux[std::size(PinmuxPads)];
                u32 gpio[std::size(GpioRegisters)];
                u32 car[std::size(CarRegisters)];
                u32 carEnb[std::size(CarBanks)], carRst[std::size(CarBanks)];
                u32 asid[std::size(DcAsidRegisters)];
                u32 hotReset, dpdStatus, dpd2Status, pwmCsr, ptb;
                u8 ldo0;
            };
            Saved g_saved;
            bool g_shown;
            uintptr_t g_frameBuffer;
            u32 g_lcdVendor;

            /*
                The display controller only reaches the low 4GB, the framebuffer's above (ours, not Horizon's): it
                reads it through the SMMU, at FrameBufferIova, an address space of its own (SmmuAsid: its page
                directory pointer saved and put back) mapping it with a page table, both of them right below it.
            */
            constexpr u32 SmmuAsid = 127;
            constexpr u32 FrameBufferIova = 0x40000000;
            constexpr size_t SmmuTablesBytes = 0x2000;
            constexpr u32 SmmuAttributes = BIT(31) | BIT(30) | BIT(29); // readable, writable, nonsecure
            constexpr u32 SmmuPdeNext = BIT(28);
            static_assert(FrameBufferBytes <= 1024 * 0x1000, "one page table");

            void SmmuFlush()
            {
                sd_card_glue::AccessSecureRegister(McPhysicalAddress + MC_SMMU_PTC_FLUSH_0, 0xFFFFFFFFu, 0);
                sd_card_glue::AccessSecureRegister(McPhysicalAddress + MC_SMMU_TLB_FLUSH, 0xFFFFFFFFu, 0);
                static_cast<void>(sd_card_glue::AccessSecureRegister(McPhysicalAddress + MC_SMMU_CONFIG));
            }

            u32 SmmuSetDirectory(u32 data)
            {
                sd_card_glue::AccessSecureRegister(McPhysicalAddress + MC_SMMU_PTB_ASID, 0xFFFFFFFFu, SmmuAsid);
                const u32 old = sd_card_glue::AccessSecureRegister(McPhysicalAddress + MC_SMMU_PTB_DATA).value_or(0);
                sd_card_glue::AccessSecureRegister(McPhysicalAddress + MC_SMMU_PTB_DATA, 0xFFFFFFFFu, data);
                SmmuFlush();
                return old;
            }

            void SmmuMapFrameBuffer()
            {
                u32 *directory = reinterpret_cast<u32 *>(g_frameBuffer - SmmuTablesBytes);
                u32 *table = directory + 0x1000 / sizeof(u32);
                std::memset(directory, 0, SmmuTablesBytes);
                for (size_t i = 0; i < FrameBufferBytes / 0x1000; i++) {
                    table[i] = static_cast<u32>((g_frameBuffer + i * 0x1000) >> 12) | SmmuAttributes;
                }
                directory[FrameBufferIova >> 22] = static_cast<u32>(reinterpret_cast<uintptr_t>(table) >> 12) | SmmuAttributes | SmmuPdeNext;
                __asm__ __volatile__("dsb sy" ::: "memory");
                g_saved.ptb = SmmuSetDirectory(static_cast<u32>(reinterpret_cast<uintptr_t>(directory) >> 12) | SmmuAttributes);
            }

            uintptr_t Disp1()   { return dd::QueryIoMapping(Disp1PhysicalAddress, 0x10000); }
            uintptr_t Dsi()     { return dd::QueryIoMapping(DsiPhysicalAddress, 0x1000); }
            uintptr_t MipiCal() { return dd::QueryIoMapping(MipiCalPhysicalAddress, 0x1000); }
            uintptr_t Pwm()     { return dd::QueryIoMapping(PwmPhysicalAddress, 0x1000); }

            void Writes(uintptr_t base, const RegisterWrite *writes, size_t count)
            {
                for (size_t i = 0; i < count; i++) {
                    reg::Write(base + writes[i].offset, writes[i].value);
                }
            }

            void SleepOrWrites(uintptr_t base, const SleepOrRegisterWrite *writes, size_t count)
            {
                for (size_t i = 0; i < count; i++) {
                    if (writes[i].kind == SleepOrRegisterWriteKind_Sleep) {
                        util::WaitMicroSeconds(writes[i].offset * 1000ul);
                    } else {
                        reg::Write(base + sizeof(u32) * writes[i].offset, writes[i].value);
                    }
                }
            }

            #define STATUS_WRITES(base, writes)          Writes(base, writes, std::size(writes))
            #define STATUS_SLEEP_OR_WRITES(base, writes) SleepOrWrites(base, writes, std::size(writes))

            void DsiCommand(u32 value)
            {
                reg::Write(Dsi() + sizeof(u32) * DSI_WR_DATA, value);
                reg::Write(Dsi() + sizeof(u32) * DSI_TRIGGER, DSI_TRIGGER_HOST);
            }

            void WaitDsiTrigger()
            {
                for (const u64 start = GetMicroSeconds(); GetMicroSeconds() - start < 250'000 && reg::Read(Dsi() + sizeof(u32) * DSI_TRIGGER) != 0;) {
                }
                util::WaitMicroSeconds(5'000);
            }

            bool SetLdo0(u8 value)
            {
                return sdmmc::impl::i2c_impl::Send(sdmmc::impl::i2c_impl::Port_5, Max77620Address, PmicLdo0Cfg, &value, 1);
            }

            void DrawText(size_t column, size_t row, const char *text, u32 color)
            {
                volatile u32 *fb = reinterpret_cast<volatile u32 *>(g_frameBuffer);
                for (; *text != '\0' && column < Columns; text++, column++) {
                    const u8 *glyph = FontData + static_cast<u8>(*text) * FontHeight;
                    for (size_t dy = 0; dy < CharHeight; dy++) {
                        const u8 bits = glyph[dy / Scale];
                        for (size_t dx = 0; dx < CharWidth; dx++) {
                            const size_t x = column * CharWidth + dx, y = row * CharHeight + dy;
                            fb[(FrameBufferWidth - 1 - x) * FrameBufferStride + y] = (bits & (0x80u >> (dx / Scale))) != 0 ? color : 0xFF000000;
                        }
                    }
                }
            }

        }

        // Where the framebuffer goes, 0 if not there: at the top of the alternate area, clear of the other instance's
        // image (the stash, past it, is the images')
        uintptr_t GetFrameBufferAddress()
        {
            const uintptr_t area = bootInfo.reservedMemoryAddress + bootInfo.requiredMemorySize +
                                   (bootInfo.numGuests - 1) * bootInfo.secondaryGuestMemorySize;
            const uintptr_t fb = util::AlignDown(area + bootInfo.alternateAreaSize - FrameBufferBytes, 0x10000);
            const uintptr_t imageEnd = area + HotSwapImageHeader::HeaderSize + HotSwap::GetAlternateImageHeader().payloadSize;
            return bootInfo.alternateAreaSize != 0 && fb - SmmuTablesBytes >= imageEnd && fb >= area ? fb : 0;
        }

        // The scrolling part, below the swap's own lines
        constexpr size_t FirstLogRow = 11;
        size_t g_logRow = FirstLogRow;

        void Line(size_t row, const char *text, u32 color = 0xFFFFFFFF)
        {
            if (!g_shown || row >= Rows) {
                return;
            }
            char padded[Columns + 1];
            size_t n = 0;
            for (; text[n] != '\0' && n < Columns; n++) {
                padded[n] = text[n];
            }
            for (; n < Columns; n++) {
                padded[n] = ' ';
            }
            padded[Columns] = '\0';
            DrawText(0, row, padded, color);
        }

        void Log(const char *text, u32 color = 0xFFC0C0C0)
        {
            if (!g_shown) {
                return;
            }
            if (g_logRow >= Rows) {
                g_logRow = FirstLogRow;
            }
            Line(g_logRow++, text, color);
            Line(g_logRow < Rows ? g_logRow : FirstLogRow, "");
        }

        // In a SwapRam session (I2C5 set up), or from ShowFromHorizon
        void Show()
        {
            // Off for now: the panel stays white (it gets no video from us yet) and the display left up going into
            // deep sleep is a suspect for a console that doesn't wake
            if (g_shown || !Enabled) {
                return;
            }
            g_frameBuffer = GetFrameBufferAddress();
            if (g_frameBuffer == 0) {
                DEBUG("EL2: status screen: no framebuffer\n");
                return;
            }
            g_logRow = FirstLogRow;
            const uintptr_t car = Car(), gpio = Gpio(), apb = ApbMisc();
            Saved &s = g_saved;
            for (size_t i = 0; i < std::size(PinmuxPads); i++) { s.pinmux[i] = reg::Read(apb + PinmuxPads[i]); }
            for (size_t i = 0; i < std::size(GpioRegisters); i++) { s.gpio[i] = reg::Read(gpio + GpioRegisters[i]); }
            for (size_t i = 0; i < std::size(CarRegisters); i++) { s.car[i] = reg::Read(car + CarRegisters[i]); }
            for (size_t i = 0; i < std::size(CarBanks); i++) {
                s.carEnb[i] = reg::Read(car + CarBanks[i].enb);
                s.carRst[i] = reg::Read(car + CarBanks[i].rst);
            }
            SmmuMapFrameBuffer();
            for (size_t i = 0; i < std::size(DcAsidRegisters); i++) {
                s.asid[i] = sd_card_glue::AccessSecureRegister(DcAsidRegisters[i]).value_or(0);
                sd_card_glue::AccessSecureRegister(DcAsidRegisters[i], 0xFFFFFFFFu, BIT(31) | SmmuAsid);
            }
            s.hotReset = sd_card_glue::AccessSecureRegister(McPhysicalAddress + MC_CLIENT_HOTRESET_CTRL).value_or(0);
            sd_card_glue::AccessSecureRegister(McPhysicalAddress + MC_CLIENT_HOTRESET_CTRL, HotResetDc, 0);
            s.dpdStatus = sd_card_glue::AccessSecureRegister(PmcBase + APBDEV_PMC_IO_DPD_STATUS).value_or(0);
            s.dpd2Status = sd_card_glue::AccessSecureRegister(PmcBase + APBDEV_PMC_IO_DPD2_STATUS).value_or(0);
            s.ldo0 = 0;
            static_cast<void>(sdmmc::impl::i2c_impl::Query(&s.ldo0, 1, sdmmc::impl::i2c_impl::Port_5, Max77620Address, PmicLdo0Cfg));

            // Black, then the display up as fusee brings it up, from where a cold boot starts it: the display blocks in
            // reset (Horizon's settings gone with it), the panel in reset and without its +-5V
            std::memset(reinterpret_cast<void *>(g_frameBuffer), 0, FrameBufferBytes);
            reg::ClearBits(gpio + GpioPort6Out1, 0x7);
            reg::ClearBits(gpio + GpioPort3Out0, 0x3);
            reg::Write(car + CLK_RST_CONTROLLER_RST_DEV_H_SET, BIT(24) | BIT(16));
            reg::Write(car + CLK_RST_CONTROLLER_RST_DEV_L_SET, BIT(28) | BIT(27));
            util::WaitMicroSeconds(50'000);
            const bool ldo0 = SetLdo0(0xD0);
            reg::Write(car + CLK_RST_CONTROLLER_RST_DEV_H_CLR, BIT(24) | BIT(16));            // MIPI_CAL, DSI
            reg::Write(car + CLK_RST_CONTROLLER_CLK_ENB_H_SET, BIT(24) | BIT(16));
            reg::Write(car + CLK_RST_CONTROLLER_RST_DEV_L_CLR, BIT(28) | BIT(27));            // HOST1X, DISP1
            reg::Write(car + CLK_RST_CONTROLLER_CLK_ENB_L_SET, BIT(28) | BIT(27));
            reg::Write(car + CLK_RST_CONTROLLER_CLK_ENB_X_SET, BIT(17));                      // UART_FST_MIPI_CAL
            reg::Write(car + CLK_RST_CONTROLLER_CLK_SOURCE_UART_FST_MIPI_CAL, (0u << 29) | 10); // PLLP_OUT3, /6
            reg::Write(car + CLK_RST_CONTROLLER_CLK_ENB_W_SET, BIT(19));                      // DSIA_LP
            reg::Write(car + CLK_RST_CONTROLLER_CLK_SOURCE_DSIA_LP, (0u << 29) | 10);         // PLLP_OUT0, /6
            const bool dpd = sd_card_glue::AccessSecureRegister(PmcBase + APBDEV_PMC_IO_DPD_REQ, 3u << 30, 1u << 30).has_value() &&
                             sd_card_glue::AccessSecureRegister(PmcBase + APBDEV_PMC_IO_DPD2_REQ, 3u << 30, 1u << 30).has_value();
            for (const uintptr_t pad : PinmuxPads) {
                reg::ClearBits(apb + pad, BIT(4));                                             // not tristated
            }
            reg::SetBits(gpio + GpioPort3Cnf0, 0x3);
            reg::SetBits(gpio + GpioPort3Oe0, 0x3);
            reg::SetBits(gpio + GpioPort3Out0, 0x1);
            util::WaitMicroSeconds(10'000);
            reg::SetBits(gpio + GpioPort3Out0, 0x2);
            util::WaitMicroSeconds(10'000);
            reg::SetBits(gpio + GpioPort6Cnf1, 0x7);
            reg::SetBits(gpio + GpioPort6Oe1, 0x7);
            reg::SetBits(gpio + GpioPort6Out1, 0x2);
            reg::Write(MipiCal() + MIPI_CAL_MIPI_BIAS_PAD_CFG2, 0);

            STATUS_WRITES(car, DisplayConfigPlld01Erista);
            STATUS_SLEEP_OR_WRITES(Disp1(), DisplayConfigDc01);
            STATUS_WRITES(Dsi(), DisplayConfigDsi01Init01);
            STATUS_WRITES(Dsi(), DisplayConfigDsi01Init02Erista);
            STATUS_WRITES(Dsi(), DisplayConfigDsi01Init03);
            STATUS_WRITES(Dsi(), DisplayConfigDsi01Init05);
            STATUS_WRITES(Dsi(), DisplayConfigDsiPhyTimingErista);
            STATUS_WRITES(Dsi(), DisplayConfigDsi01Init06);
            STATUS_WRITES(Dsi(), DisplayConfigDsiPhyTimingErista);
            STATUS_WRITES(Dsi(), DisplayConfigDsi01Init07);
            util::WaitMicroSeconds(10'000);
            reg::SetBits(gpio + GpioPort6Out1, 0x4);                                         // backlight reset
            util::WaitMicroSeconds(60'000);
            reg::Write(Dsi() + sizeof(u32) * DSI_BTA_TIMING, 0x50204);
            DsiCommand(0x337);
            WaitDsiTrigger();
            DsiCommand(0x406);
            WaitDsiTrigger();
            reg::Write(Dsi() + sizeof(u32) * DSI_HOST_CONTROL, DSI_HOST_CONTROL_TX_TRIG_HOST | DSI_HOST_CONTROL_IMM_BTA | DSI_HOST_CONTROL_CS | DSI_HOST_CONTROL_ECC);
            for (const u64 start = GetMicroSeconds(); GetMicroSeconds() - start < 150'000 && (reg::Read(Dsi() + sizeof(u32) * DSI_HOST_CONTROL) & DSI_HOST_CONTROL_IMM_BTA) != 0;) {
            }
            util::WaitMicroSeconds(5'000);
            u32 response[3];
            for (u32 &word : response) {
                word = reg::Read(Dsi() + sizeof(u32) * DSI_RD_DATA);
            }
            g_lcdVendor = ((response[2] & 0xFF) == 0x10 ? 0 : (response[2] >> 8) & 0xFF00) | (response[2] & 0xFF);
            switch (g_lcdVendor) {
                case 0x10:
                    STATUS_SLEEP_OR_WRITES(Dsi(), DisplayConfigJdiSpecificInit01);
                    break;
                case 0xF20:
                case 0xF30:
                    DsiCommand(0x1105);
                    util::WaitMicroSeconds(180'000);
                    reg::Write(Dsi() + sizeof(u32) * DSI_WR_DATA, 0x439);
                    DsiCommand(0x9483FFB9);
                    util::WaitMicroSeconds(5'000);
                    reg::Write(Dsi() + sizeof(u32) * DSI_WR_DATA, 0x739);
                    reg::Write(Dsi() + sizeof(u32) * DSI_WR_DATA, g_lcdVendor == 0xF20 ? 0x751548B1 : 0x711148B1);
                    DsiCommand(0x143209);
                    util::WaitMicroSeconds(5'000);
                    DsiCommand(0x2905);
                    break;
                default:
                    DsiCommand(0x1105);
                    util::WaitMicroSeconds(120'000);
                    DsiCommand(0x2905);
                    break;
            }
            util::WaitMicroSeconds(20'000);
            STATUS_WRITES(car, DisplayConfigPlld02Erista);
            STATUS_WRITES(Dsi(), DisplayConfigDsi01Init08);
            STATUS_WRITES(Dsi(), DisplayConfigDsiPhyTimingErista);
            STATUS_SLEEP_OR_WRITES(Dsi(), DisplayConfigDsi01Init09);
            reg::Write(Disp1() + sizeof(u32) * DC_DISP_DISP_CLOCK_CONTROL, SHIFT_CLK_DIVIDER(4));
            STATUS_WRITES(Dsi(), DisplayConfigDsi01Init10);
            util::WaitMicroSeconds(10'000);
            STATUS_WRITES(MipiCal(), DisplayConfigMipiCal01);
            STATUS_WRITES(MipiCal(), DisplayConfigMipiCal02Erista);
            STATUS_WRITES(Dsi(), DisplayConfigDsi01Init11Erista);
            STATUS_WRITES(MipiCal(), DisplayConfigMipiCal03Erista);
            STATUS_WRITES(MipiCal(), DisplayConfigMipiCal04);
            util::WaitMicroSeconds(10'000);
            STATUS_SLEEP_OR_WRITES(Disp1(), DisplayConfigDc02);

            // fusee's framebuffer setup, our framebuffer in it (as the SMMU shows it to the display)
            SleepOrRegisterWrite frameBufferConfig[std::size(DisplayConfigFrameBuffer)];
            for (size_t i = 0; i < std::size(DisplayConfigFrameBuffer); i++) {
                frameBufferConfig[i] = DisplayConfigFrameBuffer[i];
                if (frameBufferConfig[i].kind == SleepOrRegisterWriteKind_Write && frameBufferConfig[i].offset == DC_WINBUF_START_ADDR) {
                    frameBufferConfig[i].value = FrameBufferIova;
                }
            }
            STATUS_SLEEP_OR_WRITES(Disp1(), frameBufferConfig);
            util::WaitMicroSeconds(35'000);

            // The backlight: its enable, and its PWM at full duty (Horizon's sleep stopped it)
            reg::Write(car + CLK_RST_CONTROLLER_CLK_ENB_L_SET, BIT(17));
            reg::Write(car + CLK_RST_CONTROLLER_RST_DEV_L_CLR, BIT(17));
            s.pwmCsr = reg::Read(Pwm() + PWM_CONTROLLER_PWM_CSR);
            reg::Write(Pwm() + PWM_CONTROLLER_PWM_CSR, BIT(31) | (0xFFu << 16));
            reg::SetBits(gpio + GpioPort6Out1, 0x1);

            g_shown = true;
            DEBUG(
                "EL2: status screen: up (panel 0x%x, framebuffer 0x%lx, LDO0 0x%x%s, DPD %s)\n", g_lcdVendor, g_frameBuffer,
                s.ldo0, ldo0 ? "" : " UNSET", dpd ? "off" : "UNTOUCHED"
            );
            DEBUG(
                "EL2: status screen: panel response %08x %08x %08x, DSI status 0x%x, DC command 0x%x, window A options 0x%x, "
                "PLLD 0x%x, DISP1 source 0x%x, DPD status 0x%x/0x%x (were 0x%x/0x%x), GPIO I out 0x%x, V out 0x%x\n",
                response[0], response[1], response[2], reg::Read(Dsi() + sizeof(u32) * DSI_STATUS),
                reg::Read(Disp1() + sizeof(u32) * DC_CMD_DISPLAY_COMMAND), reg::Read(Disp1() + sizeof(u32) * DC_WIN_WIN_OPTIONS),
                reg::Read(car + 0xD0), reg::Read(car + 0x138),
                sd_card_glue::AccessSecureRegister(PmcBase + APBDEV_PMC_IO_DPD_STATUS).value_or(~0u),
                sd_card_glue::AccessSecureRegister(PmcBase + APBDEV_PMC_IO_DPD2_STATUS).value_or(~0u), s.dpdStatus, s.dpd2Status,
                reg::Read(gpio + GpioPort3Out0), reg::Read(gpio + GpioPort6Out1)
            );
            DEBUG(
                "EL2: status screen: DC int 0x%x, window A start 0x%x, SMMU config 0x%x, directory 0x%x (was 0x%x), DC ASID 0x%x\n",
                reg::Read(Disp1() + sizeof(u32) * DC_CMD_INT_STATUS), reg::Read(Disp1() + sizeof(u32) * DC_WINBUF_START_ADDR),
                sd_card_glue::AccessSecureRegister(McPhysicalAddress + MC_SMMU_CONFIG).value_or(~0u),
                static_cast<u32>((g_frameBuffer - SmmuTablesBytes) >> 12), s.ptb,
                sd_card_glue::AccessSecureRegister(DcAsidRegisters[0]).value_or(~0u)
            );
            util::WaitMicroSeconds(100'000);
            DEBUG(
                "EL2: status screen: 100ms on: DC int 0x%x, state control 0x%x, power 0x%x, disp win options 0x%x\n",
                reg::Read(Disp1() + sizeof(u32) * DC_CMD_INT_STATUS), reg::Read(Disp1() + sizeof(u32) * DC_CMD_STATE_CONTROL),
                reg::Read(Disp1() + sizeof(u32) * 0x36), reg::Read(Disp1() + sizeof(u32) * DC_DISP_DISP_WIN_OPTIONS)
            );
            DEBUG(
                "EL2: status screen: DSI control 0x%x power 0x%x host 0x%x status 0x%x, PMC powergate 0x%x\n",
                reg::Read(Dsi() + sizeof(u32) * DSI_CONTROL), reg::Read(Dsi() + sizeof(u32) * DSI_POWER_CONTROL),
                reg::Read(Dsi() + sizeof(u32) * DSI_HOST_CONTROL), reg::Read(Dsi() + sizeof(u32) * DSI_STATUS),
                sd_card_glue::AccessSecureRegister(PmcBase + APBDEV_PMC_PWRGATE_STATUS).value_or(~0u)
            );
            DEBUG(
                "EL2: status screen: MC int 0x%x, error 0x%x at 0x%x\n",
                sd_card_glue::AccessSecureRegister(McPhysicalAddress + 0x0).value_or(~0u),
                sd_card_glue::AccessSecureRegister(McPhysicalAddress + 0x8).value_or(~0u),
                sd_card_glue::AccessSecureRegister(McPhysicalAddress + 0xC).value_or(~0u)
            );
            // Development aid: the background (where the window isn't, or isn't fetched) red
            constexpr u32 DcDispBlendBackgroundColor = 0x4E4;
            reg::Write(Disp1() + sizeof(u32) * DcDispBlendBackgroundColor, 0xFF0000FF);
            reg::Write(Disp1() + sizeof(u32) * DC_CMD_STATE_CONTROL, GENERAL_UPDATE);
            reg::Write(Disp1() + sizeof(u32) * DC_CMD_STATE_CONTROL, GENERAL_ACT_REQ);
        }

        /*
            From a trap of Horizon's, I2C5 (which Horizon's own driver still owns) borrowed for the panel's supply (LDO0)
            around fn: its clock, reset and controller registers put back as found afterwards.
        */
        template<typename F>
        void WithBorrowedI2c5(F fn)
        {
            constexpr uintptr_t I2c5PhysicalAddress = 0x7000D000;
            constexpr size_t I2cConfigRegisters[] = {
                0x00, 0x04, 0x08, 0x0C, 0x10, 0x20, 0x2C, 0x30, 0x34, 0x5C, 0x64, 0x6C, 0x84, 0x94, 0x98, 0x9C, 0xA0,
            };
            constexpr size_t I2cConfigLoad = 0x8C;
            const uintptr_t car = Car(), i2c = dd::QueryIoMapping(I2c5PhysicalAddress, 0x1000);
            const u32 rstH = reg::Read(car + CLK_RST_CONTROLLER_RST_DEVICES_H), enbH = reg::Read(car + CLK_RST_CONTROLLER_CLK_OUT_ENB_H);
            const u32 sourceI2c5 = reg::Read(car + CLK_RST_CONTROLLER_CLK_SOURCE_I2C5);
            const bool i2cWasUp = (enbH & CarI2c5Bit) != 0 && (rstH & CarI2c5Bit) == 0;
            u32 i2cRegisters[std::size(I2cConfigRegisters)] = {};
            if (i2cWasUp) {
                for (size_t i = 0; i < std::size(I2cConfigRegisters); i++) {
                    i2cRegisters[i] = reg::Read(i2c + I2cConfigRegisters[i]);
                }
            }
            sd_card_glue::ResetDriverState();
            EnableI2c5();
            sdmmc::impl::i2c_impl::SetRegisterAddress(sdmmc::impl::i2c_impl::Port_5, i2c);
            sdmmc::impl::i2c_impl::Initialize(sdmmc::impl::i2c_impl::Port_5);

            fn();

            if (i2cWasUp) {
                reg::Write(car + CLK_RST_CONTROLLER_CLK_SOURCE_I2C5, sourceI2c5);
                for (size_t i = 0; i < std::size(I2cConfigRegisters); i++) {
                    reg::Write(i2c + I2cConfigRegisters[i], i2cRegisters[i]);
                }
                reg::Write(i2c + I2cConfigLoad, BIT(0));
                for (const u64 start = GetMicroSeconds(); (reg::Read(i2c + I2cConfigLoad) & BIT(0)) != 0 && GetMicroSeconds() - start < 10'000;) {
                }
            } else {
                SetCarBit(CLK_RST_CONTROLLER_RST_DEV_H_SET, CLK_RST_CONTROLLER_RST_DEV_H_CLR, CarI2c5Bit, true);
                reg::Write(car + CLK_RST_CONTROLLER_CLK_SOURCE_I2C5, sourceI2c5);
                SetCarBit(CLK_RST_CONTROLLER_CLK_ENB_H_SET, CLK_RST_CONTROLLER_CLK_ENB_H_CLR, CarI2c5Bit, (enbH & CarI2c5Bit) != 0);
                SetCarBit(CLK_RST_CONTROLLER_RST_DEV_H_SET, CLK_RST_CONTROLLER_RST_DEV_H_CLR, CarI2c5Bit, (rstH & CarI2c5Bit) != 0);
            }
        }

        void Hide();

        // From a trap of Horizon's, on its way to sleep (its other cores still running, its display already off): the
        // framebuffer's 1GB identity-mapped (uncacheable; it stays so, SwapRam's session finds it mapped)
        void ShowFromHorizon()
        {
            if (g_shown || !Enabled) {
                return;
            }
            const uintptr_t fb = GetFrameBufferAddress();
            if (fb == 0) {
                return;
            }
            volatile u64 *table = reinterpret_cast<volatile u64 *>(MemoryMap::ttblVa);
            if ((table[fb >> IdentityBlockShift] & 1) == 0) {
                MemoryMap::MapIdentityBlock(fb, false);
            }
            WithBorrowedI2c5(Show);
        }

        // The same, for a sleep that doesn't switch after all: off again before the deep sleep goes on
        void HideFromHorizon()
        {
            if (g_shown) {
                WithBorrowedI2c5(Hide);
            }
        }

        void Hide()
        {
            if (!g_shown) {
                return;
            }
            g_shown = false;
            const uintptr_t car = Car(), gpio = Gpio(), apb = ApbMisc();
            const Saved &s = g_saved;

            // As fusee's FinalizeDisplay: backlight, panel power, the display blocks in reset with their clocks off
            reg::ClearBits(gpio + GpioPort6Out1, 0x1);
            reg::Write(Pwm() + PWM_CONTROLLER_PWM_CSR, s.pwmCsr);
            reg::ClearBits(gpio + GpioPort6Out1, 0x4);
            util::WaitMicroSeconds(10'000);
            reg::ClearBits(gpio + GpioPort3Out0, 0x2);
            util::WaitMicroSeconds(10'000);
            reg::ClearBits(gpio + GpioPort3Out0, 0x1);
            util::WaitMicroSeconds(10'000);
            reg::Write(Dsi() + sizeof(u32) * DSI_PAD_CONTROL_0,
                       DSI_PAD_CONTROL_VS1_PULLDN_CLK | DSI_PAD_CONTROL_VS1_PULLDN(0xF) | DSI_PAD_CONTROL_VS1_PDIO_CLK | DSI_PAD_CONTROL_VS1_PDIO(0xF));
            reg::Write(Dsi() + sizeof(u32) * DSI_POWER_CONTROL, 0);

            // Then as Horizon left it: the display's resets and clocks (resets first; only the bits we touched: the
            // SD card session's own, among others, aren't ours to undo), clock sources and PLLD, pins, LDO0, pad
            // power, the display controller's memory client
            constexpr u32 TouchedBits[std::size(CarBanks)] = {
                BIT(27) | BIT(28) | BIT(17),    // L: DISP1, HOST1X, PWM
                BIT(16) | BIT(24),              // H: DSI, MIPI_CAL
                0,                              // U
                0,                              // V
                BIT(19),                        // W: DSIA_LP
                BIT(17),                        // X: UART_FST_MIPI_CAL
                0,                              // Y
            };
            for (size_t i = 0; i < std::size(CarBanks); i++) {
                const uintptr_t rstSet = CarBanks[i].rstClr - 4, enbClr = CarBanks[i].enbSet + 4;
                reg::Write(car + rstSet, s.carRst[i] & ~reg::Read(car + CarBanks[i].rst) & TouchedBits[i]);
                reg::Write(car + enbClr, ~s.carEnb[i] & reg::Read(car + CarBanks[i].enb) & TouchedBits[i]);
            }
            for (size_t i = 0; i < std::size(CarRegisters); i++) { reg::Write(car + CarRegisters[i], s.car[i]); }
            for (size_t i = 0; i < std::size(GpioRegisters); i++) { reg::Write(gpio + GpioRegisters[i], s.gpio[i]); }
            for (size_t i = 0; i < std::size(PinmuxPads); i++) { reg::Write(apb + PinmuxPads[i], s.pinmux[i]); }
            static_cast<void>(SetLdo0(s.ldo0));
            if (s.dpdStatus != 0) {
                sd_card_glue::AccessSecureRegister(PmcBase + APBDEV_PMC_IO_DPD_REQ, 0xFFFFFFFFu, (2u << 30) | (s.dpdStatus & 0x3FFFFFFF));
            }
            if (s.dpd2Status != 0) {
                sd_card_glue::AccessSecureRegister(PmcBase + APBDEV_PMC_IO_DPD2_REQ, 0xFFFFFFFFu, (2u << 30) | (s.dpd2Status & 0x3FFFFFFF));
            }
            sd_card_glue::AccessSecureRegister(McPhysicalAddress + MC_CLIENT_HOTRESET_CTRL, HotResetDc, s.hotReset);
            for (size_t i = 0; i < std::size(DcAsidRegisters); i++) {
                sd_card_glue::AccessSecureRegister(DcAsidRegisters[i], 0xFFFFFFFFu, s.asid[i]);
            }
            static_cast<void>(SmmuSetDirectory(s.ptb));
            DEBUG("EL2: status screen: off again\n");
        }

    }

    void StatusScreenNote(const char *text, bool problem)
    {
        if (!status_screen::g_shown) {
            status_screen::ShowFromHorizon();
            status_screen::Line(1, "Thermosphere hot swap", 0xFF40C0FF);
            status_screen::Line(2, "Going to sleep: FS lets go of the SD card");
        }
        status_screen::Log(text, problem ? 0xFF4040FF : 0xFFC0C0C0);
    }

    void StatusScreenOff()
    {
        status_screen::HideFromHorizon();
    }

    namespace {

        u64 g_lastProgressUs;

        void ShowTransferProgress(bool save, u32 role, size_t megabytesDone, size_t megabytesTotal, u64 startUs)
        {
            const u64 now = GetMicroSeconds();
            if (now - g_lastProgressUs < 250'000 && megabytesDone != megabytesTotal) {
                return;
            }
            g_lastProgressUs = now;
            const u64 us = now - startUs;
            char text[128];
            std::sprintf(
                text, "%s %c: %lu / %lu MB, %lu MB/s", save ? "Saving   " : "Restoring", role == 0 ? 'A' : 'B', megabytesDone,
                megabytesTotal, us != 0 ? megabytesDone * 1'000'000ul / us : 0
            );
            status_screen::Line(save ? 4 : 6, text);
            char bar[] = "[                                        ]";
            for (size_t i = 0; megabytesTotal != 0 && i < 40 * megabytesDone / megabytesTotal; i++) {
                bar[1 + i] = '#';
            }
            status_screen::Line(save ? 5 : 7, bar, 0xFF40C0FF);
        }

    }

    void RestoreColdbootPowerState()
    {
        ENSURE(!g_session.active && currentCoreCtx->IsBootCore());
        g_mmcProbeSummaryLength = 0;
        g_mmcProbeSummary[0] = '\0';
        RestoreColdbootIoPower();
        RestoreColdbootPmic({
            0x00,                           // CNFGGLBL1
            0x12,
            0x22,                           // SD_CFG2
            0x23, 0x24, 0x25, 0x26,         // LDO0, LDO1 (off)
            0x2B,                           // LDO4 (VDD_RTC, at its sleep voltage)
            0x2F, 0x30,                     // LDO6 (off)
            0x41, 0x42,                     // ONOFFCNFG1/2 (sleep enable)
        });
        DEBUG("EL2: power as on coldboot again:%s\n", g_mmcProbeSummary);
    }

    void SdCard::MarkLogSaveStart()
    {
        g_logSaveStart = DebugLogGetWrittenSize();
    }

    void SdCard::SaveLogFromScratch()
    {
        ENSURE(!g_session.active);
        if (!HotSwap::IsAlternateImageAvailable()) {
            return;
        }

        // The running Horizon has SDMMC1 behind the SMMU: physical addresses meanwhile, as Initialize wants
        constexpr uintptr_t AsidRegister = McPhysicalAddress + MC_SMMU_SDMMC1A_ASID;
        const auto asid = sd_card_glue::AccessSecureRegister(AsidRegister);
        if (!asid.has_value() || !sd_card_glue::AccessSecureRegister(AsidRegister, 0xFFFFFFFFu, 0).has_value()) {
            DEBUG("EL2: SD log save: SDMMC1's ASID register is out of reach\n");
            return;
        }
        ON_SCOPE_EXIT { sd_card_glue::AccessSecureRegister(AsidRegister, 0xFFFFFFFFu, *asid); };
        if (const Result result = Initialize(); R_FAILED(result)) {
            DEBUG("EL2: SD log save: the card didn't come up (0x%x)\n", result.GetValue());
            return;
        }
        const HotSwapImageHeader &image = HotSwap::GetAlternateImageHeader();
        const auto swapFile = image.swapFiles[0];
        const uintptr_t buffer = GetDmaBufferAddress();
        Result result = Read(swapFile.sector, 1, buffer);
        const auto *header = reinterpret_cast<const volatile SwapFileHeader *>(buffer);
        const bool matches = R_SUCCEEDED(result) && header->magic == SwapFileHeader::Magic && header->role == 0 &&
                             header->nonce == image.swapNonce && header->sectorCount == swapFile.sectorCount;
        DEBUG("EL2: SD log save: swap file header %s (0x%x), saving the log there\n", matches ? "matches" : "MISMATCH", result.GetValue());
        if (matches) {
            static_cast<void>(SaveLogToSwapFile(swapFile.sector, buffer));
        }
        Finalize(FinalState::PoweredOff);
    }

    SdCard::SwapResult SdCard::SwapRam(u32 saveRole, std::optional<u32> restoreRole, const HotSwap::FreeMemoryReport *freeMemory)
    {
        ENSURE(!g_session.active && saveRole < 2 && (!restoreRole.has_value() || *restoreRole < 2));
        if (!HotSwap::IsAlternateImageAvailable()) {
            return SwapResult_NotSaved;
        }
        const HotSwapImageHeader &image = HotSwap::GetAlternateImageHeader();
        const uintptr_t ramEnd = bootInfo.reservedMemoryAddress;
        constexpr u32 headerAreaSectors = SwapFileHeader::SwapHeaderAreaSize / SectorSize;
        if ((ramEnd - GuestRamStart) / SwapBlockSize > SwapMaxBlocks || (ramEnd - GuestRamStart) % SwapBlockSize != 0 ||
            GetDmaBufferSize() < DmaReadStagingOffset + StagingRoom || RingSize() < 64 * SwapBlockSize) {
            DEBUG("EL2: RAM swap: RAM up to 0x%lx is more than we keep track of, or the DMA window or the stash is too small\n", ramEnd);
            return SwapResult_NotSaved;
        }
        if (restoreRole.has_value() && *restoreRole != saveRole && !g_stashImages[*restoreRole].valid) {
            DEBUG("EL2: RAM swap: no image of instance %u to bring back\n", *restoreRole);
            return SwapResult_NotSaved;
        }
        for (const u32 role : {saveRole, restoreRole.value_or(saveRole)}) {
            if (image.swapFiles[role].sectorCount < headerAreaSectors + (ramEnd - DramStart) / SectorSize) {
                DEBUG("EL2: RAM swap: swap file %u too small (%u sectors)\n", role, image.swapFiles[role].sectorCount);
                return SwapResult_NotSaved;
            }
        }

        // The last core, on Horizon's way to deep sleep: Horizon's SDMMC1 setup (ASID: physical addresses meanwhile)
        // and its hold of SDMMC1 off memory (let through meanwhile) put back afterwards; the card, which FS powered
        // down (see HotSwap's FsSleep), from scratch, and off again afterwards (FS identifies it on wake)
        SetWatchdog(10);
        ON_SCOPE_EXIT { SetWatchdog(0); };
        constexpr uintptr_t AsidRegister = McPhysicalAddress + MC_SMMU_SDMMC1A_ASID;
        constexpr uintptr_t HotResetCtrl = McPhysicalAddress + MC_CLIENT_HOTRESET_CTRL;
        constexpr uintptr_t HotResetStatus = McPhysicalAddress + MC_CLIENT_HOTRESET_STATUS;
        constexpr u32 Sdmmc1HotReset = BIT(29);
        const auto asid = sd_card_glue::AccessSecureRegister(AsidRegister);
        if (!asid.has_value() || !sd_card_glue::AccessSecureRegister(AsidRegister, 0xFFFFFFFFu, 0).has_value()) {
            DEBUG("EL2: RAM swap: SDMMC1's ASID register is out of reach\n");
            return SwapResult_NotSaved;
        }
        const bool heldOff = (sd_card_glue::AccessSecureRegister(HotResetCtrl).value_or(0) & Sdmmc1HotReset) != 0;
        if (heldOff) {
            sd_card_glue::AccessSecureRegister(HotResetCtrl, Sdmmc1HotReset, 0);
        }
        ON_SCOPE_EXIT {
            sd_card_glue::AccessSecureRegister(AsidRegister, 0xFFFFFFFFu, *asid);
            if (heldOff) {
                sd_card_glue::AccessSecureRegister(HotResetCtrl, Sdmmc1HotReset, Sdmmc1HotReset);
                bool held = false;
                for (const u64 start = GetMicroSeconds(); !held && GetMicroSeconds() - start < 100'000;) {
                    held = (sd_card_glue::AccessSecureRegister(HotResetStatus).value_or(0) & Sdmmc1HotReset) != 0;
                }
                DEBUG("EL2: RAM swap: SDMMC1 held off memory again: %s\n", held ? "yes" : "NO");
            }
        };

        if (const Result result = Initialize(); R_FAILED(result)) {
            DEBUG("EL2: RAM swap: the card didn't come up (0x%x)\n", result.GetValue());
            return SwapResult_NotSaved;
        }
        ON_SCOPE_EXIT { Finalize(FinalState::PoweredOff); };

        // The swap files as the boot chain made them this boot
        const uintptr_t buffer = GetDmaBufferAddress();
        // Development aid: how the swap went, into the booted instance's swap file (the log area SaveLogLive and
        // DumpSavedLog use), whatever the deep sleep and the wake do afterwards
        ON_SCOPE_EXIT {
            DEBUG("EL2: RAM swap: saving our log to the card\n");
            static_cast<void>(SaveLogToSwapFile(image.swapFiles[0].sector, buffer));
        };
        for (const u32 role : {saveRole, restoreRole.value_or(saveRole)}) {
            const auto swapFile = image.swapFiles[role];
            const Result result = Read(swapFile.sector, 1, buffer);
            const auto *header = reinterpret_cast<const volatile SwapFileHeader *>(buffer);
            if (R_FAILED(result) || header->magic != SwapFileHeader::Magic || header->role != role ||
                header->nonce != image.swapNonce || header->sectorCount != swapFile.sectorCount) {
                DEBUG("EL2: RAM swap: swap file %u header mismatch (0x%x)\n", role, result.GetValue());
                return SwapResult_NotSaved;
            }
        }

        // Horizon's RAM, cacheable (but in the 1GB the driver's buffers are in, which it maps uncacheable first),
        // with Horizon's last dirty lines in it (this core's caches and the L2; the other cores are off)
        MapIdentity(GuestRamStart, ramEnd - GuestRamStart, true);
        cpu::CleanInvalidateAllDataCaches();

        // That 1GB, cacheable, for the CPU (see CpuView); what went through it written back before it goes
        g_cachedViewPa = util::AlignDown(GetDmaWindow(), 1ul << 30);
        MemoryMap::MapAliasBlock(CachedViewVa, g_cachedViewPa, true);
        ON_SCOPE_EXIT {
            cpu::CleanInvalidateAllDataCaches();
            MemoryMap::UnmapAliasBlock(CachedViewVa);
            g_cachedViewPa = 0;
        };

        // On the screen meanwhile (off again before the card goes down, as Horizon's sleep left the display)
        status_screen::Show();
        ON_SCOPE_EXIT {
            util::WaitMicroSeconds(1'500'000);
            status_screen::Hide();
        };
        {
            char text[96];
            status_screen::Line(1, "Thermosphere hot swap", 0xFF40C0FF);
            std::sprintf(
                text, "%c (%s) -> %c (%s)", saveRole == 0 ? 'A' : 'B', saveRole == 0 ? "booted" : "other",
                saveRole == 0 ? 'B' : 'A', restoreRole.has_value() ? "resumes" : "starts from scratch"
            );
            status_screen::Line(2, text);
        }

        // What its kernel says is free, by our blocks, into the stash first (its bitmap is in the RAM about to go)
        const u64 *freeMap = nullptr;
        if (freeMemory != nullptr) {
            const auto &report = *freeMemory;
            const size_t blocks = (ramEnd - GuestRamStart) / SwapBlockSize;
            const uintptr_t bitmapEnd = report.bitmapAddress + util::AlignUp(report.numBlocks, BITSIZEOF(u64)) / BITSIZEOF(u8);
            if (report.blockSize == SwapBlockSize && report.base % SwapBlockSize == 0 && report.base <= GuestRamStart &&
                report.bitmapAddress % sizeof(u64) == 0 && report.bitmapAddress >= GuestRamStart && bitmapEnd <= ramEnd &&
                bitmapEnd > report.bitmapAddress) {
                const u64 *const kernelBits = CpuView<const u64>(report.bitmapAddress);
                u64 *const map = CpuView<u64>(StashAddress() + StashFreeMapOffset);
                std::memset(map, 0, StashFreeMapBytes);
                const size_t first = (GuestRamStart - report.base) / SwapBlockSize;
                size_t free = 0;
                for (size_t b = 0; b < blocks && first + b < report.numBlocks; b++) {
                    const size_t k = first + b;
                    if (((kernelBits[k / BITSIZEOF(u64)] >> (k % BITSIZEOF(u64))) & 1) != 0) {
                        map[b / BITSIZEOF(u64)] |= u64(1) << (b % BITSIZEOF(u64));
                        free++;
                    }
                }
                freeMap = map;
                DEBUG("EL2: RAM swap: instance %u's kernel says %lu MB are free\n", saveRole, (free * SwapBlockSize) >> 20);
            } else {
                DEBUG(
                    "EL2: RAM swap: free memory report ignored (bitmap 0x%lx, base 0x%lx, blocks of 0x%lx, %lu of them)\n",
                    report.bitmapAddress, report.base, report.blockSize, report.numBlocks
                );
            }
        }

        // One pass that swaps them; for an instance swapping with itself, one that saves it, then one that brings it back
        const size_t ramMegabytes = (ramEnd - GuestRamStart) >> 20;
        const auto pass = [&](std::optional<u32> out, std::optional<u32> in) -> Result {
            ConveyorStats stats;
            const u64 t = GetMicroSeconds();
            const Result result = RunConveyor(out, in, ramEnd, out.has_value() ? freeMap : nullptr, stats);
            const u64 us = GetMicroSeconds() - t;
            DEBUG(
                "EL2: RAM swap: %lu MB of RAM in %lu ms; instance %d out: %lu MB (%lu to the card, %lu MB free left out), "
                "instance %d in: %lu MB (%lu from the card): 0x%x\n", ramMegabytes, us / 1000, out.has_value() ? static_cast<int>(*out) : -1,
                (stats.savedRing + stats.savedCard) >> 20, stats.savedCard >> 20, (stats.freeBlocks * SwapBlockSize) >> 20,
                in.has_value() ? static_cast<int>(*in) : -1, (stats.restoredRing + stats.restoredCard) >> 20, stats.restoredCard >> 20,
                result.GetValue()
            );
            return result;
        };
        const bool self = restoreRole == saveRole;
        Result result = pass(saveRole, self ? std::nullopt : restoreRole);
        if (self && R_SUCCEEDED(result)) {
            result = pass(std::nullopt, restoreRole);
        }
        // What we zeroed and decompressed into RAM
        cpu::CleanInvalidateAllDataCaches();
        if (R_SUCCEEDED(result)) {
            status_screen::Line(9, restoreRole.has_value() ? "Done: the other instance resumes on wake" : "Done: the other instance starts on wake", 0xFF40FF40);
            return SwapResult_Done;
        }
        // Only saving leaves RAM as it was; anything coming back over it, part one, part the other
        const bool untouched = !restoreRole.has_value() || (self && !g_stashImages[saveRole].valid);
        status_screen::Line(9, untouched ? "Saving failed: waking up as before" : "Both images lost", 0xFF4040FF);
        return untouched ? SwapResult_NotSaved : SwapResult_Lost;
    }

    u64 SdCard::SaveLogLive(u32 excludedCores, bool coldbootArea)
    {
        ENSURE(!g_session.active);
        const uintptr_t dmaWindow = GetDmaWindow();
        if (dmaWindow == 0) {
            return LiveTestResult_NoDmaWindow;
        }
        if (!HotSwap::IsAlternateImageAvailable()) {
            return LiveTestResult_NoSwapFile;
        }
        const HotSwapImageHeader &image = HotSwap::GetAlternateImageHeader();

        LiveSession session;
        u64 result = session.Begin(excludedCores);
        if (result == LiveTestResult_Success) {
            const uintptr_t buffer = GetDmaBufferAddress();
            MapIdentity(dmaWindow, bootInfo.dmaWindowSize);
            cpu::CleanInvalidateDataCacheRange(reinterpret_cast<const void *>(buffer), SavedLogSize);
            result = CheckSwapFileHeader(session, image, 0, buffer);
            if (result == LiveTestResult_Success) {
                // The memory clock: Horizon's pcv changes it, from where the boot chain or a wake left it
                DEBUG("EL2: live save: EMC clock source 0x%x\n", reg::Read(Car() + CLK_RST_CONTROLLER_CLK_SOURCE_EMC));
                FillSavedLog(buffer);
                cpu::CleanInvalidateDataCacheRange(reinterpret_cast<const void *>(buffer), SavedLogSize);
                const u32 sector = image.swapFiles[0].sector + 1 + (coldbootArea ? SavedLogSize / SectorSize : 0);
                if (!session.Transfer(sector, SavedLogSize / SectorSize, buffer, true)) {
                    result = LiveTestResult_WriteFailed;
                }
            }
            UnmapIdentity();
        }
        session.End();
        return result;
    }

    u64 SdCard::DumpSavedLog(bool coldbootArea)
    {
        ENSURE(!g_session.active);
        const uintptr_t dmaWindow = GetDmaWindow();
        if (dmaWindow == 0) {
            return LiveTestResult_NoDmaWindow;
        }
        if (!HotSwap::IsAlternateImageAvailable()) {
            return LiveTestResult_NoSwapFile;
        }
        const HotSwapImageHeader &image = HotSwap::GetAlternateImageHeader();

        // Read and printed with Horizon stopped (into our log only: quick), from the DMA buffer
        LiveSession session;
        u64 result = session.Begin();
        if (result == LiveTestResult_Success) {
            const uintptr_t buffer = GetDmaBufferAddress();
            MapIdentity(dmaWindow, bootInfo.dmaWindowSize);
            cpu::CleanInvalidateDataCacheRange(reinterpret_cast<const void *>(buffer), SavedLogSize);
            result = CheckSwapFileHeader(session, image, 0, buffer);
            if (result == LiveTestResult_Success) {
                const u32 sector = image.swapFiles[0].sector + 1 + (coldbootArea ? SavedLogSize / SectorSize : 0);
                if (!session.Transfer(sector, SavedLogSize / SectorSize, buffer, false)) {
                    result = LiveTestResult_ReadFailed;
                } else {
                    cpu::CleanInvalidateDataCacheRange(reinterpret_cast<const void *>(buffer), SavedLogSize);
                    const auto *text = reinterpret_cast<const char *>(buffer);
                    const size_t length = strnlen(text, SavedLogSize);
                    constexpr size_t Piece = 200;
                    for (size_t position = 0; position < length; position += Piece) {
                        char piece[Piece + 1];
                        const size_t n = std::min(Piece, length - position);
                        std::memcpy(piece, text + position, n);
                        piece[n] = '\0';
                        DEBUG("%s", piece);
                    }
                }
            }
            UnmapIdentity();
        }
        session.End();
        return result;
    }

    u32 SdCard::SetSleepEntryTestStage(u32 stage)
    {
        g_sleepEntryTestStage = std::min<u32>(stage, SleepEntryTestStage_RoundTripAll);
        DEBUG("EL2: SD sleep entry test: stage %u from the next deep sleep on\n", g_sleepEntryTestStage);
        return g_sleepEntryTestStage;
    }

    /*
        Horizon's way to deep sleep, at its last step: the primary guest's CPU_SUSPEND, on the only core left. All of its
        drivers have put their devices to sleep and the console is still powered: FS has put the card to sleep (sdmmc
        PutSdCardToSleep: still powered and selected at its RCA, the controller in reset), the pinmux driver the pins in
        their sleep configuration. Up to the stage set (SetSleepEntryTestStage):
            - Observe: what Horizon's driver had set up (see SdCommandProxy::GetGuestSleepRegisters), the hardware's state;
            - Bypass: SDMMC1 bypasses the SMMU, then back;
            - Wake: also wakes the card up the way Horizon's driver does on wake, from that, the pins as on coldboot
              (CMD13 only, no data), then puts the card back to sleep the way Horizon's driver does, and everything else
              as it was found;
            - Header: also reads the booted instance's swap file header (DMA), and saves the log into that file (see
              SaveLogToSwapFile);
            - Read: also reads sector 0 and the first 64MB, and saves the log again, before putting it back to sleep;
            - RoundTrip256, RoundTripAll: instead of Read, saves the first 256MB of Horizon's RAM (all of it), overwrites
              it, restores it from the card, and checks it (see RunRamRoundTrip); then saves the log again.
        From Bypass on, under the watchdog (see SetWatchdog).
        Nothing is written to the card but the log and the RAM image, into the swap file. Horizon finding its card (and
        its RAM) on wake is the other half of the test.
    */
    void SdCard::RunSleepEntryTest()
    {
        ENSURE(!g_session.active);
        const u32 stage = g_sleepEntryTestStage;
        if (stage == SleepEntryTestStage_Off) {
            return;
        }

        const auto registers = SdCommandProxy::GetGuestSleepRegisters();
        const auto rca = SdCommandProxy::GetGuestRca();
        const uintptr_t dmaWindow = GetDmaWindow();
        const bool inReset = (reg::Read(Car() + CLK_RST_CONTROLLER_RST_DEVICES_L) & CarSdmmc1Bit) != 0;
        DEBUG(
            "EL2: SD sleep entry test (stage %u): sleep registers %s, RCA %s, DMA window 0x%lx, coldboot test %s, SDMMC1 %s\n",
            stage, registers.has_value() ? "yes" : "NO", rca.has_value() ? "yes" : "NO", dmaWindow,
            g_coldbootSectorCount != 0 ? "yes" : "NO", inReset ? "in reset" : "NOT in reset"
        );
        if (!registers.has_value() || !rca.has_value() || dmaWindow == 0 || g_coldbootSectorCount == 0 || !inReset) {
            return;
        }

        // What Horizon's driver had: SDR50 and SDR104 set the controller up the same way, the clock aside (the coldboot
        // self-test's choice decides, it's the same as Horizon's driver makes)
        const SdCommandProxy::GuestSleepRegisters &r = *registers;
        const u32 voltage = (r.powerControl >> 1) & 7;
        const bool signalling1_8V = (r.hostControl2 & BIT(3)) != 0;
        const u32 uhsMode = r.hostControl2 & 7;
        const sdmmc::BusPower busPower = voltage == 5 ? sdmmc::BusPower_1_8V : sdmmc::BusPower_3_3V;
        const sdmmc::BusWidth busWidth =
            (r.hostControl & BIT(5)) != 0 ? sdmmc::BusWidth_8Bit : (r.hostControl & BIT(1)) != 0 ? sdmmc::BusWidth_4Bit : sdmmc::BusWidth_1Bit;
        sdmmc::SpeedMode speedMode;
        if (!signalling1_8V) {
            speedMode = (r.hostControl & BIT(2)) != 0 ? sdmmc::SpeedMode_SdCardHighSpeed : sdmmc::SpeedMode_SdCardDefaultSpeed;
        } else if (uhsMode == 0) {
            speedMode = sdmmc::SpeedMode_SdCardSdr12;
        } else {
            speedMode = g_coldbootSpeedMode == sdmmc::SpeedMode_SdCardSdr50 ? sdmmc::SpeedMode_SdCardSdr50 : sdmmc::SpeedMode_SdCardSdr104;
        }
        const u8 tapValue = static_cast<u8>(r.vendorClockCntrl >> 16);
        DEBUG(
            "EL2: SD sleep entry test: Horizon's controller: host 0x%02x power 0x%02x clock 0x%04x host2 0x%04x "
            "vendor clock 0x%08x tuning 0x%08x; RCA 0x%04x\n",
            r.hostControl, r.powerControl, r.clockControl, r.hostControl2, r.vendorClockCntrl, r.vendorTuningCntrl0, *rca
        );
        if ((voltage != 5 && voltage != 7) || (signalling1_8V && uhsMode != 0 && uhsMode != 3)) {
            DEBUG("EL2: SD sleep entry test: bus voltage %u / UHS mode %u not supported\n", voltage, uhsMode);
            return;
        }
        DumpHardwareState("sleep entry", false);
        if (stage == SleepEntryTestStage_Observe) {
            return;
        }

        // Horizon's FS reaches memory through the SMMU, our buffer is physical: SDMMC1 bypasses it meanwhile
        SetWatchdog(5);
        ON_SCOPE_EXIT { SetWatchdog(0); };
        constexpr uintptr_t AsidRegister = McPhysicalAddress + MC_SMMU_SDMMC1A_ASID;
        const auto asid = sd_card_glue::AccessSecureRegister(AsidRegister);
        if (!asid.has_value() || !sd_card_glue::AccessSecureRegister(AsidRegister, 0xFFFFFFFFu, 0).has_value()) {
            DEBUG("EL2: SD sleep entry test: SDMMC1's ASID register is out of reach\n");
            return;
        }
        DEBUG("EL2: SD sleep entry test: SDMMC1 ASID 0x%x, bypassing the SMMU\n", *asid);
        if (stage == SleepEntryTestStage_Bypass) {
            const bool restored = sd_card_glue::AccessSecureRegister(AsidRegister, 0xFFFFFFFFu, *asid).has_value();
            DEBUG("EL2: SD sleep entry test: SDMMC1 ASID restored: %s\n", restored ? "yes" : "NO");
            return;
        }

        // On its way to deep sleep, Horizon holds SDMMC1 off memory (memory controller client hot reset, as for every
        // device it put to sleep): its DMA would never complete, and the memory controller would never be idle again
        // for the deep sleep. Let it through meanwhile, then hold it off again once it's idle, as found.
        constexpr uintptr_t HotResetCtrl = McPhysicalAddress + MC_CLIENT_HOTRESET_CTRL;
        constexpr uintptr_t HotResetStatus = McPhysicalAddress + MC_CLIENT_HOTRESET_STATUS;
        constexpr u32 Sdmmc1HotReset = BIT(29);
        const bool heldOff = (sd_card_glue::AccessSecureRegister(HotResetCtrl).value_or(0) & Sdmmc1HotReset) != 0;
        if (heldOff) {
            sd_card_glue::AccessSecureRegister(HotResetCtrl, Sdmmc1HotReset, 0);
        }
        DEBUG(
            "EL2: SD sleep entry test: SDMMC1 %s off memory; hot reset ctrl/status now 0x%x/0x%x\n", heldOff ? "was held" : "wasn't held",
            sd_card_glue::AccessSecureRegister(HotResetCtrl).value_or(~0u), sd_card_glue::AccessSecureRegister(HotResetStatus).value_or(~0u)
        );

        const u64 start = GetMicroSeconds();
        g_session = {};
        g_session.dmaWindow = dmaWindow;
        // Horizon's RAM cacheable for the round trip, at the speed of the card rather than of uncached accesses (the
        // caches are dealt with, see RunRamRoundTrip; the driver does it for its buffers): first, the DMA window may be
        // in the same 1GB
        const bool roundTrip = stage >= SleepEntryTestStage_RoundTrip256;
        const u64 roundTripBytes = stage == SleepEntryTestStage_RoundTrip256 ? 256ul << 20 : ~0ul;
        if (roundTrip) {
            MapIdentity(DramStart, GetRoundTripEnd(roundTripBytes) - DramStart, true);
        }
        MapIdentity(dmaWindow, bootInfo.dmaWindowSize);
        SaveHardwareState(g_session.saved);
        const bool pinsApplied = ApplyColdbootPins();
        g_session.active = true;
        g_session.cardActive = true; // Finalize puts it back to sleep whatever happens (see AwakenSleepingCard)
        g_session.sectorCount = g_coldbootSectorCount;
        g_session.speedMode = speedMode;
        g_session.busWidth = busWidth;
        g_session.rca = *rca;
        DEBUG("EL2: SD sleep entry test: pins %s, waking the card up\n", pinsApplied ? "as on coldboot" : "LEFT AS FOUND");

        u32 deviceStatus = 0;
        Result result = sd_card_glue::AwakenSleepingCard(&deviceStatus, *rca, g_coldbootSectorCount, busPower, busWidth, speedMode, tapValue);
        DEBUG(
            "EL2: SD sleep entry test: woken up (%s, %u-bit, %s, tap %u) in %lu us: 0x%x, card status 0x%08x (state %u)\n",
            GetSpeedModeName(), busWidth == sdmmc::BusWidth_4Bit ? 4 : busWidth == sdmmc::BusWidth_8Bit ? 8 : 1,
            busPower == sdmmc::BusPower_1_8V ? "1.8V" : "3.3V", tapValue, GetMicroSeconds() - start, result.GetValue(),
            deviceStatus, (deviceStatus >> 9) & 0xF
        );
        if (R_FAILED(result)) {
            DumpHardwareState("sleep entry, wake-up failed", false);
        }

        // The booted instance's swap file header, as the boot chain wrote it this boot: then the log goes past it
        const uintptr_t buffer = GetDmaBufferAddress();
        std::optional<u32> logSector;
        u32 swapFileSectorCount = 0;
        if (stage >= SleepEntryTestStage_Header && R_SUCCEEDED(result) && HotSwap::IsAlternateImageAvailable()) {
            const HotSwapImageHeader &image = HotSwap::GetAlternateImageHeader();
            const auto swapFile = image.swapFiles[0];
            if (swapFile.sectorCount > SwapFileHeader::SwapHeaderAreaSize / SectorSize) {
                result = Read(swapFile.sector, 1, buffer);
                const auto *header = reinterpret_cast<const volatile SwapFileHeader *>(buffer);
                const bool matches = header->magic == SwapFileHeader::Magic && header->role == 0 &&
                                     header->nonce == image.swapNonce && header->sectorCount == swapFile.sectorCount;
                DEBUG("EL2: SD sleep entry test: swap file header: 0x%x, %s\n", result.GetValue(), matches ? "matches" : "MISMATCH");
                if (R_SUCCEEDED(result) && matches) {
                    logSector = swapFile.sector;
                    swapFileSectorCount = swapFile.sectorCount;
                    const Result saved = SaveLogToSwapFile(*logSector, buffer);
                    DEBUG("EL2: SD sleep entry test: log saved into the swap file: 0x%x\n", saved.GetValue());
                }
            }
        }

        if (roundTrip && logSector.has_value()) {
            // Once: minutes of a black screen on every sleep (the wake screen's own timeout included) look like a hang
            g_sleepEntryTestStage = SleepEntryTestStage_Off;
            const bool intact = RunRamRoundTrip(*logSector, swapFileSectorCount, roundTripBytes);
            DEBUG("EL2: SD sleep entry test: Horizon's RAM %s; test off until set again\n", intact ? "as it was" : "NOT RESTORED, Horizon will crash");
            static_cast<void>(SaveLogToSwapFile(*logSector, buffer));
        }

        if (stage == SleepEntryTestStage_Read && R_SUCCEEDED(result)) {
            u32 sector0Crc = 0, done = 0;
            u64 readUs = 0;
            result = Read(0, 1, buffer);
            if (R_SUCCEEDED(result)) {
                sector0Crc = Crc32(reinterpret_cast<const volatile u8 *>(buffer), SectorSize);
                const u64 readStart = GetMicroSeconds();
                for (; done < SelfTestTransfers && R_SUCCEEDED(result); done++) {
                    result = Read(done * SelfTestTransferSectors, SelfTestTransferSectors, buffer);
                }
                readUs = GetMicroSeconds() - readStart;
                if (R_FAILED(result)) {
                    done--;
                }
            }
            const u64 rate = readUs != 0 ? done * 100ul * 1'000'000ul / readUs : 0; // hundredths of MB/s
            DEBUG(
                "EL2: SD sleep entry test: 0x%x; sector 0 CRC32 0x%08x (coldboot: 0x%08x); read %u MB in %lu us (%lu.%02lu MB/s)\n",
                result.GetValue(), sector0Crc, g_selfTestSector0Crc, done, readUs, rate / 100, rate % 100
            );
            if (logSector.has_value()) {
                DEBUG("EL2: SD sleep entry test: putting the card back to sleep next\n");
                static_cast<void>(SaveLogToSwapFile(*logSector, buffer));
            }
        }

        FinalizeImpl(FinalState::Selected);
        sd_card_glue::AccessSecureRegister(AsidRegister, 0xFFFFFFFFu, *asid);
        bool heldOffAgain = !heldOff;
        if (heldOff) {
            sd_card_glue::AccessSecureRegister(HotResetCtrl, Sdmmc1HotReset, Sdmmc1HotReset);
            for (const u64 holdStart = GetMicroSeconds(); !heldOffAgain && GetMicroSeconds() - holdStart < 100'000;) {
                heldOffAgain = (sd_card_glue::AccessSecureRegister(HotResetStatus).value_or(0) & Sdmmc1HotReset) != 0;
            }
        }
        DEBUG(
            "EL2: SD sleep entry test: card back to sleep, SDMMC1 ASID restored, held off memory again: %s; %lu us in all\n",
            heldOffAgain ? "yes" : "NO", GetMicroSeconds() - start
        );
    }

#endif

}

#endif
