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
#include "../../drivers/tegra/hvisor_drivers_tegra_uart.hpp"

/* Tegra X1 (T210), GICv2 (GIC-400). See hvisor_platform.hpp for the interface. */

namespace ams::hvisor::platform {

    constexpr inline uintptr_t GicdPhysicalAddress = 0x50041000ul;
    constexpr inline uintptr_t GiccPhysicalAddress = 0x50042000ul;
    constexpr inline uintptr_t GichPhysicalAddress = 0x50044000ul;
    constexpr inline uintptr_t GicvPhysicalAddress = 0x50046000ul;

    constexpr inline u32 MaintenanceIrqId           = 25;
    constexpr inline u32 HypervisorTimerIrqId       = 26;
    constexpr inline u32 GuestVirtualTimerIrqId     = 27;
    constexpr inline u32 GuestPhysicalTimerIrqId    = 30;

    constexpr inline u32 Stage2AddressSpaceSize = 36;

    /* UART-A to UART-D (UART-E is unused). Bit 0 of the flags: invert TX. */
    constexpr inline u32 DefaultUartId      = 2; // UART-C
    constexpr inline u32 DefaultUartFlags   = 1;
    constexpr inline u32 NumUarts           = 4;

    using Uart = drivers::tegra::Uart;

    void MapDevices();

    Uart &GetUart(u32 id);
    u32 GetUartIrqId(u32 id);
    void InitializeUart(u32 id, u32 baudRate, u32 flags);

    uintptr_t ConfigureStage2();
    u64 *GetPrimaryStage2Table(uintptr_t pa);

    /*
        The memory of the secondary guests is set aside by the boot chain (see BootInfo), at the top of DRAM.
        What they see: their RAM where DRAM starts, a console where UART-A is.
    */
    constexpr inline uintptr_t SecondaryGuestRamIpa         = 0x80000000ul;

    GuestConfig GetSecondaryGuestConfig(u32 id);
    bool AreSecondaryGuestsPresent();
    void LoadSecondaryGuests();
    bool IsPrimaryGuestRam(uintptr_t address, size_t size);
    bool IsResumeButtonComboHeld();
    bool WritePrimaryGuestDeviceRegister(uintptr_t address, size_t size, u32 value);
    bool ReadPrimaryGuestDeviceRegister(uintptr_t address, size_t size, u32 *outValue);
    // Hot swap development aid: the primary guest's reads of I2C5 (the PMIC's bus) trapped (see HotSwap::FilterPmicBusRead)
    // or not (as on boot)
    void SetPmicBusReadsTrapped(bool trapped);

    /*
        Tegra (Nintendo) only, hot swap (see GuestMenu), the primary guest stopped: the buttons the guest menu uses that
        are down (MenuButton bits), the power button's from the PMIC over I2C5 (see ReadPmicRegisterLive); whether
        volume down is (its GPIO only).
    */
    enum MenuButton : u32 {
        MenuButton_VolumeUp     = BIT(0),
        MenuButton_VolumeDown   = BIT(1),
        MenuButton_Power        = BIT(2),
    };
    u32 ReadMenuButtons();
    bool IsVolumeDownHeld();
    // Tegra (Nintendo) only, hot swap: the panel's backlight off now (its enable pin; Horizon's display driver turns it
    // back on, on wake or boot)
    void TurnBacklightOff();

    /*
        Tegra (Nintendo) only, hot swap, the primary guest stopped while its I2C5 driver is between transfers (see
        HotSwap::FilterPmicBusRead): a register of the PMIC's, through I2C5 as the guest's driver has it set up (what
        ours changes in the controller, back as found afterwards).
    */
    std::optional<u8> ReadPmicRegisterLive(u8 reg);

    // Tegra (Nintendo) only, development aid, from a trap of the primary guest's: Horizon stopped, the PMIC's interrupt
    // registers through I2C5 as above, into our log (the clear-on-read ones last: they're cleared)
    void LogPmicInterruptsLive();

    // Tegra (Nintendo) only, hot swap, no card I/O meanwhile: the DMA window's buffer, mapped cacheable, as scratch
    // memory (address, size); then unmapped, out of the caches
    std::optional<std::pair<uintptr_t, size_t>> MapScratchMemory();
    void UnmapScratchMemory();

    bool CaptureScreen(Screen &screen);
    std::optional<uintptr_t> GetScreenPage(size_t offset);

    /*
        Tegra only. Watchdog 3 and timer 8, from any core (the secure monitor leaves them non-secure for us; the reset
        comes on the timer's 4th expiry): the console resets after seconds, unless called again (0: off). For where a
        hang would leave the console on and unreachable (on the way to deep sleep, starting another Horizon instance):
        the reset keeps the PMC's state, and DRAM has a chance to keep our log until the next boot reads it.
    */
    void SetWatchdog(u32 seconds);

    // Tegra only, from any core: the SoC's microsecond counter (TIMERUS), which counts from its reset
    u32 ReadMicrosecondCounter();

    /*
        Tegra (Nintendo) only, boot core, on wake, nothing of the SD card's in use: the PMIC's and its RTC's interrupt
        status, which Horizon's boot sysmodule takes its boot reason from, logged and cleared (reading does). For a
        Horizon instance starting from scratch on a wake (see HotSwap): an RTC alarm the other one set would make it
        take the boot for a "quasi-off" one, which shuts down or reboots. See hvisor_sd_card.cpp (its I2C driver).
    */
    void ClearPmicWakeInterrupts();

    /*
        Tegra (Nintendo) only. Development aid: the PMC's wake sources (status, mask, level) logged, and with pmic (boot
        core, I2C5 not in use) the PMIC's interrupt registers that reading doesn't clear. See hvisor_sd_card.cpp.
    */
    void LogWakeState(const char *when, bool pmic);

    /*
        Tegra (Nintendo) only. For a deep sleep whose entry took long (hot swap): the wake events the PMC latched
        meanwhile cleared, and only the power button left to wake it (Joy-Cons and Bluetooth, told about the sleep,
        wake it in the dark otherwise); RestoreWakeSources, on the wake, puts Horizon's wake sources back.
    */
    void QuietenWakeSources();
    void RestoreWakeSources();

    /*
        Tegra (Nintendo) only, boot core, nothing of the SD card's in use. For the deep sleep after a swap: the PMIC's RTC
        interrupts every second (its 1s tick unmasked), which wakes the console right away (see HotSwap); on wake,
        RestorePmicRtcTickWake puts Horizon's RTC interrupt mask back and clears the tick's interrupt (whether there was
        anything to put back).
    */
    void EnablePmicRtcTickWake();
    bool RestorePmicRtcTickWake();

    /*
        Tegra (Nintendo) only, boot core. Every pin's pinmux and pad configuration and the GPIO controllers' configuration,
        as the boot chain leaves them (saved on coldboot, before Horizon starts), and put back for a Horizon instance
        starting from scratch on a wake (see HotSwap): the one that slept left them in its sleep configuration (parked,
        tristated), which its drivers undo on its wake, and which the early drivers of a cold-booting one (emummc's
        SD card driver among them) don't expect. See hvisor_sd_card.cpp.
        Also the clock and reset controller's device clock enables and resets (saved with the pins): RestoreColdbootClocks
        enables and releases what the boot chain left enabled and released and the wake didn't (CL-DVFS, I2C1, I2C5...).
    */
    void SaveColdbootPinState();
    void RestoreColdbootPinState();
    void RestoreColdbootClocks();

    /*
        Tegra (Nintendo) only, boot core, development aid (needs the SD self-test's coldboot PMIC snapshot): for a Horizon
        instance starting from scratch on a wake (see HotSwap), what the one that slept set up for deep sleep and only its
        own wake undoes, as on coldboot again: the PMC's I/O pad power, the PMIC's regulators it turned off or down and its
        sleep enable. Not its GPIOs (GPIO6 back to an input cut the power), nor SD0/SD1 (the running Horizon's voltages).
    */
    void RestoreColdbootPowerState();

    // Tegra (Nintendo) only, boot core, development aid: the clock and reset controller's and the PMC's registers that
    // differ from what the boot chain left (saved with the pins), logged
    void LogDeviceRegistersDiff();

    /*
        Tegra (Nintendo) only, development aid: the hot swap status screen (see hvisor_sd_card.cpp), from a trap of
        Horizon's on its way to sleep. StatusScreenNote: brings the display up if it isn't (the hypervisor's own
        framebuffer), then adds a line (red if problem). StatusScreenOff: the display off again, as Horizon's sleep left
        it (for a sleep that doesn't switch; a switch turns it off itself).
    */
    void StatusScreenNote(const char *text, bool problem = false);
    void StatusScreenOff();

}
