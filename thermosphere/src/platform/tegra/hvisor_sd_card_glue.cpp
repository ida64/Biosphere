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

#include "hvisor_sd_card_glue.hpp"

#if defined(PLATFORM_TEGRA_T210_NINTENDO)

#include <vapours.hpp>
#include <sdmmc/impl/sdmmc_port_sd_card0.hpp>
#include <sdmmc/impl/sdmmc_port_mmc0.hpp>
#include <sdmmc/impl/sdmmc_port_gc_asic0.hpp>
#include <sdmmc/impl/sdmmc_select_sdmmc_controller.hpp>
#include <sdmmc/impl/sdmmc_sd_card_device_accessor.hpp>
#include <sdmmc/impl/sdmmc_io_impl.board.nintendo_nx.hpp>
#include <sdmmc/impl/sdmmc_timer.hpp>

#include "../../hvisor_memory_map.hpp"
#include "../../hvisor_exception_stack_frame.hpp"
#include "../../traps/hvisor_traps_smc.hpp"
#include "../../cpu/hvisor_cpu_caches.hpp"
#include "../../cpu/hvisor_cpu_instructions.hpp"
#include "../../cpu/hvisor_cpu_sysreg_general.hpp"

// The driver's global state (see linker.ld): .bss only, it has no .data
extern "C" u8 __sdmmc_state_start__[], __sdmmc_state_end__[];

namespace ams::sdmmc::impl {

    namespace {

        // Constructed by ResetDriverState, before every use: they query their MMIO mappings when constructed,
        // and those don't survive deep sleep (the boot core builds the translation table anew on every boot).
        constinit util::TypedStorage<SdmmcControllerForPortSdCard0> g_sdCard0HostController;
        constinit util::TypedStorage<SdCardDeviceAccessor> g_sdCard0DeviceAccessor;

    }

    IHostController *GetHostControllerOfPortSdCard0()
    {
        return util::GetPointer(g_sdCard0HostController);
    }

    IDeviceAccessor *GetDeviceAccessorOfPortSdCard0()
    {
        return util::GetPointer(g_sdCard0DeviceAccessor);
    }

    SdCardDeviceAccessor *GetSdCardDeviceAccessorOfPortSdCard0()
    {
        return util::GetPointer(g_sdCard0DeviceAccessor);
    }

    // The eMMC and the game card are Horizon's alone: the driver aborts if anything asks for them.
    IHostController *GetHostControllerOfPortMmc0()      { return nullptr; }
    IDeviceAccessor *GetDeviceAccessorOfPortMmc0()      { return nullptr; }
    IHostController *GetHostControllerOfPortGcAsic0()   { return nullptr; }
    IDeviceAccessor *GetDeviceAccessorOfPortGcAsic0()   { return nullptr; }

}

namespace ams::hvisor::platform::sd_card_glue {

    namespace {

        // Only MMIO the driver uses goes there, a page at a time; the PMC is accessed through the secure monitor.
        struct IoMapping {
            uintptr_t pa;
            size_t size;
            uintptr_t va;
        };

        constexpr size_t MaxIoMappings = 16;

        // Mappings come and go with the translation table, which the boot core builds anew on every boot: hence
        // .tempbss, which it clears on every boot as well. Within a boot, the same VA is given back every time.
        TEMPORARY constinit IoMapping g_ioMappings[MaxIoMappings]{};
        TEMPORARY constinit size_t g_numIoMappings = 0;

        constinit u64 g_timerStartTick = 0;
        constinit u64 g_timerFrequency = 0;

        constexpr uintptr_t PmcPhysicalAddress = 0x7000E400ul;
        constexpr uintptr_t PmcPhysicalEnd     = 0x7000F000ul;

        bool IsPmcAddress(uintptr_t pa)
        {
            return pa >= PmcPhysicalAddress && pa < PmcPhysicalEnd;
        }

        u64 GetTick()
        {
            cpu::isb();
            return THERMOSPHERE_GET_SYSREG(cntpct_el0);
        }

    }

    uintptr_t QueryIoMapping(uintptr_t pa, size_t size)
    {
        for (size_t i = 0; i < g_numIoMappings; i++) {
            const IoMapping &mapping = g_ioMappings[i];
            if (pa >= mapping.pa && size <= mapping.size && pa - mapping.pa <= mapping.size - size) {
                return mapping.va + (pa - mapping.pa);
            }
        }

        // The PMC only answers secure accesses: mapping it would only get us aborts
        ENSURE(!IsPmcAddress(pa) && g_numIoMappings < MaxIoMappings);

        const uintptr_t alignedPa = pa & ~0xFFFul;
        const size_t alignedSize = ((pa + size + 0xFFFul) & ~0xFFFul) - alignedPa;
        const uintptr_t va = MemoryMap::MapPlatformMmio(alignedPa, alignedSize);

        // The entries were invalid before: no TLB entry can be stale, but the table walker must see them
        cpu::dsb();
        cpu::TlbInvalidateEl2Local();
        cpu::dsb();
        cpu::isb();

        g_ioMappings[g_numIoMappings++] = { alignedPa, alignedSize, va };
        return va + (pa - alignedPa);
    }

    std::optional<u32> AccessSecureRegister(uintptr_t address, u32 mask, u32 value)
    {
        ExceptionStackFrame frame{};
        frame.x[0] = 0xC3000008; // ReadWriteRegister
        frame.x[1] = address;
        frame.x[2] = mask;
        frame.x[3] = value;
        traps::CallSmc1(&frame);
        return frame.x[0] == 0 ? std::optional<u32>{static_cast<u32>(frame.x[1])} : std::nullopt;
    }

    void ResetDriverState()
    {
        std::memset(__sdmmc_state_start__, 0, __sdmmc_state_end__ - __sdmmc_state_start__);

        g_timerFrequency = THERMOSPHERE_GET_SYSREG(cntfrq_el0);
        g_timerStartTick = GetTick();

        util::ConstructAt(sdmmc::impl::g_sdCard0HostController);
        util::ConstructAt(sdmmc::impl::g_sdCard0DeviceAccessor, util::GetPointer(sdmmc::impl::g_sdCard0HostController));
    }

    void PowerOffCard()
    {
        using namespace sdmmc::impl;

        // As Sdmmc1Controller::PowerOffForRegisterControl and its PowerController do it, from any state. The PMIC's
        // LDO2 is the I/O supply (1.8V/3.3V), POW_SD_EN (GPIO E4) switches the card's own 3.3V supply.
        R_ABORT_UNLESS(SetSdCardVoltageValue(1'800'000));
        WaitMicroSeconds(150);
        pinmux_impl::SetPinAssignment(pinmux_impl::PinAssignment_Sdmmc1OutputHigh);

        R_ABORT_UNLESS(SetSdCardVoltageEnabled(false));
        WaitMicroSeconds(4000);

        gpio_impl::OpenSession(gpio_impl::GpioPadName_PowSdEn);
        gpio_impl::SetValue(gpio_impl::GpioPadName_PowSdEn, gpio_impl::GpioValue_Low);
        gpio_impl::SetDirection(gpio_impl::GpioPadName_PowSdEn, gpio_impl::Direction_Output);

        // Long enough for the card's supply to discharge
        WaitMicroSeconds(239000);

        // SDMMC1 I/O rail off, pads back in 3.3V mode, as after a power-off by the driver
        constexpr u32 sdmmc1Bit = reg::EncodeMask(PMC_REG_BITS_MASK(NO_IOPOWER_SDMMC1));
        static_assert(sdmmc1Bit == reg::EncodeMask(PMC_REG_BITS_MASK(PWR_DET_VAL_SDMMC1)));
        ENSURE(AccessSecureRegister(PmcPhysicalAddress + APBDEV_PMC_NO_IOPOWER, sdmmc1Bit, sdmmc1Bit).has_value());
        ENSURE(AccessSecureRegister(PmcPhysicalAddress + APBDEV_PMC_PWR_DET_VAL, sdmmc1Bit, sdmmc1Bit).has_value());

        pinmux_impl::SetPinAssignment(pinmux_impl::PinAssignment_Sdmmc1ResetState);
    }

    Result GetRca(u16 *out)
    {
        R_RETURN(sdmmc::impl::GetDeviceAccessorOfPortSdCard0()->GetRca(out));
    }

    Result AwakenSleepingCard(
        u32 *outDeviceStatus, u16 rca, u32 sectorCount, sdmmc::BusPower busPower, sdmmc::BusWidth busWidth,
        sdmmc::SpeedMode speedMode, u8 tapValue
    )
    {
        using namespace sdmmc::impl;

        ResetDriverState();
        // Not Initialize: Sdmmc1Controller's constructs its power controller, which turns the card's supply off.
        // Horizon's driver had power saving on (the card's clock only runs around commands): ours runs throughout.
        util::GetPointer(g_sdCard0HostController)->InitializeAsleep(busPower, busWidth, speedMode, tapValue, false);
        R_RETURN(util::GetPointer(g_sdCard0DeviceAccessor)->AwakenAdoptedSdCard(outDeviceStatus, rca, sectorCount, busPower == sdmmc::BusPower_1_8V));
    }

    u64 GetMicroSecondsSinceReset()
    {
        // 64-bit: this overflows after centuries, not after 71 minutes
        return (GetTick() - g_timerStartTick) * 1'000'000ul / g_timerFrequency;
    }

}

namespace ams::dd {

    uintptr_t QueryIoMapping(dd::PhysicalAddress phys_addr, size_t size)
    {
        return hvisor::platform::sd_card_glue::QueryIoMapping(phys_addr, size);
    }

    u32 ReadIoRegister(dd::PhysicalAddress phys_addr)
    {
        using namespace hvisor::platform::sd_card_glue;
        if (IsPmcAddress(phys_addr)) {
            const auto value = AccessSecureRegister(phys_addr);
            ENSURE(value.has_value());
            return *value;
        }
        return reg::Read(QueryIoMapping(phys_addr, sizeof(u32)));
    }

    void WriteIoRegister(dd::PhysicalAddress phys_addr, u32 value)
    {
        using namespace hvisor::platform::sd_card_glue;
        if (IsPmcAddress(phys_addr)) {
            ENSURE(AccessSecureRegister(phys_addr, 0xFFFFFFFFu, value).has_value());
        } else {
            reg::Write(QueryIoMapping(phys_addr, sizeof(u32)), value);
        }
    }

    // Buffers are identity-mapped as normal non-cacheable memory (see hvisor_sd_card.hpp), and maintenance by
    // address acts on the cache lines of that physical address whatever the mapping's attributes. Before a
    // transfer in either direction, the driver flushes, so that no dirty line can be written over the data the
    // controller writes; after a read, it invalidates: no line can be dirty then, so clean+invalidate is the same.
    void FlushDataCache(void *addr, size_t size)
    {
        hvisor::cpu::CleanInvalidateDataCacheRange(addr, size);
    }

    void InvalidateDataCache(void *addr, size_t size)
    {
        hvisor::cpu::CleanInvalidateDataCacheRange(addr, size);
    }

}

namespace ams::util {

    // The driver's timeouts compare 32-bit values: counting from ResetDriverState, they don't wrap within a swap.
    u32 GetMicroSeconds()
    {
        return static_cast<u32>(hvisor::platform::sd_card_glue::GetMicroSecondsSinceReset());
    }

    void WaitMicroSeconds(int us)
    {
        const u64 end = hvisor::platform::sd_card_glue::GetMicroSecondsSinceReset() + static_cast<u64>(us) + 1;
        while (hvisor::platform::sd_card_glue::GetMicroSecondsSinceReset() < end) {
            // Polling: nothing else to do, interrupts are masked
        }
    }

}

namespace ams::diag {

    // The driver aborts on what it considers programming errors (and on failing to reach the PMIC).
    NORETURN void AbortImpl(const char *expr, const char *func, const char *file, int line)
    {
        PANIC("EL2: SD card driver abort: %s:%d: %s (%s)\n", file, line, func, expr);
    }

    NORETURN void AbortImpl(const char *expr, const char *func, const char *file, int line, const char *format, ...)
    {
        AMS_UNUSED(format);
        AbortImpl(expr, func, file, line);
    }

    NORETURN void AbortImpl(const char *expr, const char *func, const char *file, int line, const ::ams::Result *result, const char *format, ...)
    {
        AMS_UNUSED(format);
        PANIC("EL2: SD card driver abort: %s:%d: %s (%s), result 0x%x\n", file, line, func, expr, result->GetValue());
    }

}

namespace ams::impl {

    NORETURN void UnexpectedDefaultImpl(const char *func, const char *file, int line)
    {
        PANIC("EL2: SD card driver: unexpected default case at %s:%d (%s)\n", file, line, func);
    }

}

#endif
