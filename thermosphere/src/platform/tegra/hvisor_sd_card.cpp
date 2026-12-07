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
        const int rtcInt = read(Max77620RtcAddress, RtcInt), rtcIntMask = read(Max77620RtcAddress, RtcIntMask);
        DEBUG(
            "EL2: PMIC wake interrupts cleared: on/off irq 0x%x, nverc 0x%x, power status 0x%x, RTC int 0x%x mask 0x%x (-1: unread)\n",
            onOffIrq, nvErc, powerStatus, rtcInt, rtcIntMask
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
