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

#include "hvisor_hot_swap.hpp"
#include "hvisor_boot_info.hpp"
#include "hvisor_core_context.hpp"
#include "hvisor_guest.hpp"
#include "hvisor_virtual_gic.hpp"
#include "hvisor_memory_map.hpp"
#include "cpu/hvisor_cpu_caches.hpp"
#include "cpu/hvisor_cpu_instructions.hpp"
#include "cpu/hvisor_cpu_sysreg_general.hpp"
#include "hvisor_generic_timer.hpp"
#include "platform/hvisor_platform.hpp"
#include "traps/hvisor_traps_smc.hpp"
#include "hvisor_synchronization.hpp"
#include "hvisor_guest_memory.hpp"
#if defined(PLATFORM_TEGRA_T210_NINTENDO)
#include "platform/tegra/hvisor_sd_command_proxy.hpp"
#if THERMOSPHERE_SD_SELFTEST
#include "hvisor_guest_pause.hpp"
#include "hvisor_guest_menu.hpp"
#include "platform/tegra/hvisor_sd_card.hpp"
#endif
#endif

namespace ams::hvisor {

    namespace {

        constexpr size_t PageSize = 0x1000;

        // How the guests map their RAM, and how we map it to copy it
        constexpr u64 NormalWriteBack = 0xFF;
        constexpr u64 InnerShareable = 3;

        // Kept across deep sleep (.bss is only cleared on coldboot)
        bool g_alternateImageAvailable;
        HotSwapImageHeader g_alternateImageHeader;
        bool g_alternateInstanceRunning;

        /*
            Per instance (0: the booted one, 1: the other), what resuming it after the other ran takes: where its last
            deep sleep resumes, whether its RAM is in its swap file, and what it put into the secure monitor that the
            other instance overwrites, as the calls that did it: the AES keyslots it loaded (LoadAesKey,
            LoadPreparedAesKey) and its kernel carveouts (SetKernelCarveoutRegion).
        */
        struct RecordedCall {
            bool valid;
            u32 smcId;
            u64 x[8];
        };
        struct InstanceState {
            bool ramSaved;
            uintptr_t resumeEntrypoint;
            u64 resumeArgument;
            RecordedCall keySlots[16];
            RecordedCall carveouts[2];
        };
        InstanceState g_instances[2];
        constexpr u32 LoadAesKeyFunctionId = 0xC3000008;          // smc #0
        constexpr u32 LoadPreparedAesKeyFunctionId = 0xC3000011;  // smc #0

        u32 RunningInstance()
        {
            return g_alternateInstanceRunning ? 1 : 0;
        }

        // What the instance put into the secure monitor (keyslots, kernel carveouts), again: once it runs again, from a
        // call of its on core 3 (the secure monitor panics on user calls from any other core; see HandleSecureMonitorCall)
        bool g_replayPending;

        void ReplaySecureMonitorCalls(const InstanceState &state)
        {
            u32 redone = 0, failed = 0;
            for (const RecordedCall *calls : {state.carveouts, state.keySlots}) {
                const size_t count = calls == state.carveouts ? std::size(state.carveouts) : std::size(state.keySlots);
                for (size_t i = 0; i < count; i++) {
                    if (!calls[i].valid) {
                        continue;
                    }
                    ExceptionStackFrame frame{};
                    std::memcpy(frame.x, calls[i].x, sizeof(calls[i].x));
                    if (calls[i].smcId == 0) {
                        traps::CallSmc0(&frame);
                    } else {
                        traps::CallSmc1(&frame);
                    }
                    redone++;
                    if (frame.x[0] != 0) {
                        failed++;
                        DEBUG("EL2: hot swap: smc #%u 0x%lx x1 0x%lx redone: 0x%lx\n", calls[i].smcId, calls[i].x[0], calls[i].x[1], frame.x[0]);
                    }
                }
            }
            DEBUG("EL2: hot swap: instance %u: %u secure monitor calls redone (%u failed)\n", RunningInstance(), redone, failed);
        }

        // What happens at the next wake (decided at the deep sleep's start, see OnSystemSuspend)
        enum class WakeAction { None, StartOther, ResumeOther, ResumeSelf };
        bool g_swapArmed;
        // The guest menu chose to switch: a press of the power button for Horizon, through ams.mitm (see SleepRequest)
        std::atomic<bool> g_sleepRequested;
        // Development aid: the next swap is the running instance's own (see ArmSelfSwap): 0 none, else a SelfSwapMode
        u32 g_selfSwapMode;
        bool g_resumeLogPending; // development aid: our log to the SD card once the resumed instance's FS is back
        bool g_skipReplays;      // development aid: the next resume leaves the secure monitor calls (SelfSwap_ResumeNoReplay)
        WakeAction g_wakeAction;

        u32 g_alternateSmcsLogged;
        u32 g_alternateRandomSmcs;
        u64 g_lastAlternateSmc;             // immediate << 32 | function id
        u64 g_lastAlternateSmcArgument;     // its x1
        bool g_alternateBootWatchdog;
        // Whether what's watched is a boot from scratch (a resume saves its log once its FS is back instead: the card
        // can't be brought up before that, see OnWake)
        bool g_watchingFreshBoot;
        // Whether it's the booted instance's coldboot (see WatchColdboot)
        bool g_watchingColdboot;
        // The other instance's: its log is saved again and again (see SampleAlternateBoot), the latest calls matter
        constexpr u32 MaxAlternateSmcsLogged = 100;
        constexpr u32 AlternateBootWatchdogSeconds = 30;
        constexpr u64 AlternateBootMaxSeconds = 90;
        // Late enough to see it come up slowly (its secure monitor calls keep the watchdog off meanwhile)
        constexpr u64 AlternateBootLogSaveSeconds = 60;
        u64 g_alternateBootStartTicks;
        std::atomic<bool> g_alternateLogSaved;

        u64 GetTicks()
        {
            cpu::isb();
            return THERMOSPHERE_GET_SYSREG(cntpct_el0);
        }

        u64 AlternateBootMaxTicks()
        {
            return AlternateBootMaxSeconds * THERMOSPHERE_GET_SYSREG(cntfrq_el0);
        }

        [[maybe_unused]] u64 AlternateBootLogSaveTicks()
        {
            return AlternateBootLogSaveSeconds * THERMOSPHERE_GET_SYSREG(cntfrq_el0);
        }

        // When the other instance last called the secure monitor (see HandleSecureMonitorCall); and how long it may be
        // silent before its log is saved (the watchdog resets the console at AlternateBootWatchdogSeconds)
        u64 g_lastAlternateSmcTicks;
        [[maybe_unused]] constexpr u64 AlternateBootSilentSeconds = 20;

#if defined(PLATFORM_TEGRA_T210_NINTENDO) && THERMOSPHERE_SD_SELFTEST
        // Once: our log to the SD card (Horizon stopped meanwhile), before anything resets the console and DRAM with
        // it. Its SD card is gone afterwards: no more restarts of the watchdog either, which resets the console soon.
        void SaveAlternateBootLog(const char *why, u32 excludedCores = 0)
        {
            if (g_alternateLogSaved.exchange(true)) {
                return;
            }
            DEBUG("EL2: hot swap: the other instance %s, saving the log to the SD card\n", why);
            // A core that doesn't leave it in time: saved all the same (it's on its way out anyway)
            if (!GuestPause::StopPrimaryForHypervisor(excludedCores)) {
                DEBUG("EL2: hot swap: not every core stopped, saving anyway\n");
            }
            platform::SdCard::SaveLogFromScratch();
            GuestPause::ReleasePrimaryFromHypervisor();
            g_alternateBootWatchdog = false;
        }
#endif

        // The secure monitor call each core is in (see NoteSmcForwarded), start 0: none
        struct SmcInFlight {
            u64 start;
            u32 smcId;
            u32 functionId;
            u64 x1, x2, x3;
        };
        SmcInFlight g_smcInFlight[MAX_CORE];
        constexpr u64 StuckSmcMs = 2000;

        // Where each core of the other instance is, every SampleSeconds while its boot is watched (see SampleAlternateBoot)
        constexpr u64 SampleSeconds = 10;
        u64 g_lastSample[MAX_CORE];
        u64 g_interruptCount[MAX_CORE];
        u32 g_interruptsSeen[256 / 32];
        u64 g_lastUserPc[MAX_CORE];         // the last interrupted user mode (EL0) code, and its page tables
        u64 g_lastUserTtbr0[MAX_CORE];
        u64 g_lastGicSample;
        // Each core's last interrupt (ticks) and where it was: a core that stops taking them for a while (stalled on a
        // bus access, say) is logged when it takes one again (see InterruptGapMs)
        u64 g_lastInterruptTicks[MAX_CORE];
        u64 g_lastInterruptPc[MAX_CORE];

        // See NoteDeviceWrite: the I2C controllers' packets, one line each (one already among the last few logged on
        // that controller, as polls are: only counted), and the other writes
        constexpr u32 MaxDeviceWritesLogged = 100;
        u32 g_deviceWritesLogged;
        constexpr size_t I2cPacketHistory = 4;
        struct I2cPacket {
            u32 words[8];
            u32 count;
            char recent[I2cPacketHistory][96];  // the last ones logged
            size_t next;
            u32 repeats;                        // of those since
        };
        I2cPacket g_i2cPackets[6];
        Spinlock g_deviceLogLock;

        // See NotePmicBusWrite: the packet on its way (its headers, its payload's first byte), the register of the last
        // write to the PMIC, the register of the PMIC read in flight, whether the bus's reads are trapped for it; what's
        // been said since it was armed; whether the next on/off interrupts read is a release of the power key's ours to
        // say (see FilterPmicBusRead)
        struct PowerKeyLie {
            bool armed;
            bool irqTopSaid, onOffIrqSaid;
            u32 words[3];
            u32 count;
            u8 firstPayloadByte;
            u8 lastRegister;
            std::optional<u8> pendingRead;
            bool readsTrapped;
        };
        constinit PowerKeyLie g_powerKeyLie = {};
        Spinlock g_powerKeyLieLock;
        constexpr uintptr_t I2cTxPacketFifo = 0x50, I2cRxFifo = 0x54;
        constexpr u8 PmicAddress = 0x3C, PmicIrqTop = 0x05, PmicOnOffIrq = 0x0B;
        // The on/off block's interrupt; its power key (EN0) going down and up again: a press and its release
        constexpr u8 IrqTopOnOff = 0x02, OnOffIrqPowerKey = 0x0C;

        // A core taking no interrupt for this long while the other instance boots: logged when it takes one again
        constexpr u64 InterruptGapMs = 300;

        // Set by FS on its way to sleep, cleared when it wakes up
        constinit std::optional<u64> g_fsSleepResult = {};
        // The kernel's on its way to sleep (see FreeMemory), cleared on wake
        constinit std::optional<HotSwap::FreeMemoryReport> g_freeMemoryReport = {};
        // Development aid: a watchdog fed by FS's sleep hook messages while a switch is armed (see HandleCall); FS
        // silent for FsSleepHangSeconds: our log to the SD card first (see SampleAlternateBoot)
        constexpr u32 FsSleepWatchdogSeconds = 30;
        constexpr u64 FsSleepHangSeconds = 12;
        constinit bool g_fsSleepWatchdog = false;
        constinit u64 g_fsLastMessageTicks = 0;
        constinit bool g_fsHangSaved = false;

        // exosphere's secmon::EmummcConfiguration, in HotSwapImageHeader::emummcConfiguration
        struct EmummcConfiguration {
            u32 magic;
            u32 type;               // 0: none
            u32 id;
            u32 fsVersion;
            union {
                u64 startSector;    // type 1, partition
                char path[0x80];    // type 2, file
            };
            char nintendoPath[0x80];
        };
        static_assert(sizeof(EmummcConfiguration) == HotSwapImageHeader::EmummcConfigurationSize);

        // Secure monitor calls whose answers differ between instances
        constexpr u32 GetConfigUserFunctionId   = 0xC3000002; // smc #0
        constexpr u32 GetConfigKernelFunctionId = 0xC3000004; // smc #1
        // x2 = physical address (the kernel translated it, which bits 8-15 say; the trap handler clears them)
        constexpr u32 GetEmummcConfigFunctionId = 0xF0000404 & ~0xFF00;
        constexpr u64 ExosphereAllowCalWritesConfigItem = 65006;
        constexpr u64 ExosphereEmummcTypeConfigItem = 65007;
        constexpr u64 SmcResultNotSupported = 1;
        // Configuration items the secure monitor only takes once per coldboot: the booted instance has set them
        constexpr u32 SetConfigUserFunctionId = 0xC3000401 & ~0xFF00; // smc #0
        constexpr u64 ExosphereApiVersionConfigItem = 65000;
        // The kernel carveouts' (memory devices can't reach) index, address and size, smc #1
        constexpr u32 SetKernelCarveoutRegionFunctionId = 0xC3000007;
        constexpr u64 SmcResultInvalidArgument = 2;
        constexpr u64 EmummcMmcNand = 0;

        // As exosphere's SmcGetEmummcConfig: the base configuration and, for a partition, its start sector in
        // registers; for a file, its path at x2; the Nintendo directory's path at x2 + 0x80.
        u64 GetEmummcConfig(ExceptionStackFrame *frame, const EmummcConfiguration &cfg)
        {
            const u64 mmc = frame->ReadRegister(1);
            const uintptr_t address = frame->ReadRegister(2);
            constexpr size_t pathSize = sizeof(cfg.nintendoPath);
            if (mmc != EmummcMmcNand) {
                return SmcResultNotSupported;
            }
            if ((address % PageSize) + 2 * pathSize > PageSize || !platform::IsPrimaryGuestRam(address, 2 * pathSize)) {
                return SmcResultInvalidArgument;
            }

            // x1 to x7: the base configuration, then the start sector for a partition
            u64 inlineOutput[7] = {};
            std::memcpy(inlineOutput, &cfg, 0x10);
            if (cfg.type == 1) {
                inlineOutput[2] = cfg.startSector;
            }
            for (u32 i = 0; i < 7; i++) {
                frame->WriteRegister(1 + i, inlineOutput[i]);
            }

            auto *page = reinterpret_cast<u8 *>(MemoryMap::MapGuestPage(address & ~(PageSize - 1), NormalWriteBack, InnerShareable, 0));
            u8 *out = page + (address % PageSize);
            if (cfg.type == 2) {
                std::memcpy(out, cfg.path, pathSize);
            }
            std::memcpy(out + pathSize, cfg.nintendoPath, pathSize);
            cpu::CleanInvalidateDataCacheRange(out, 2 * pathSize);
            MemoryMap::UnmapGuestPage(0);
            return 0;
        }

        uintptr_t GetAlternateAreaAddress()
        {
            return bootInfo.reservedMemoryAddress + bootInfo.requiredMemorySize +
                (bootInfo.numGuests - 1) * bootInfo.secondaryGuestMemorySize;
        }

        // CRC-32 (IEEE 802.3), as the loader computes it
        u32 UpdateCrc32(u32 crc, const u8 *data, size_t size)
        {
            static constinit u32 table[0x100] = {};
            if (table[1] == 0) {
                for (u32 i = 0; i < 0x100; i++) {
                    u32 c = i;
                    for (int bit = 0; bit < 8; bit++) {
                        c = (c & 1) != 0 ? (0xEDB88320u ^ (c >> 1)) : (c >> 1);
                    }
                    table[i] = c;
                }
            }

            for (size_t i = 0; i < size; i++) {
                crc = table[(crc ^ data[i]) & 0xFF] ^ (crc >> 8);
            }
            return crc;
        }

        // Copies a page between two physical addresses, through this core's two guest page slots. Returns
        // the CRC updated with what was copied (only the first size bytes count).
        u32 CopyPage(uintptr_t dst, uintptr_t src, size_t size, u32 crc)
        {
            const auto *from = reinterpret_cast<const u8 *>(MemoryMap::MapGuestPage(src, NormalWriteBack, InnerShareable, 0));
            auto *to = reinterpret_cast<u8 *>(MemoryMap::MapGuestPage(dst, NormalWriteBack, InnerShareable, 1));
            std::memcpy(to, from, PageSize);
            crc = UpdateCrc32(crc, to, size);
            cpu::CleanInvalidateDataCacheRange(to, PageSize);
            MemoryMap::UnmapGuestPage(1);
            MemoryMap::UnmapGuestPage(0);
            return crc;
        }

    }

    void HotSwap::LoadAlternateImage()
    {
        g_alternateImageAvailable = false;
        if (bootInfo.alternateAreaSize == 0) {
            return;
        }

        const uintptr_t src = bootInfo.alternateImageAddress;
        const uintptr_t dst = GetAlternateAreaAddress();
        if (src == 0 || (src & (PageSize - 1)) != 0) {
            DEBUG("EL2: hot swap: room set aside, but no image of the other instance (0x%lx)\n", src);
            return;
        }

        // The header first, to know how much there is
        CopyPage(dst, src, 0, 0);
        const auto *header = reinterpret_cast<const HotSwapImageHeader *>(MemoryMap::MapGuestPage(dst, NormalWriteBack, InnerShareable, 0));
        g_alternateImageHeader = *header;
        MemoryMap::UnmapGuestPage(0);

        const auto &h = g_alternateImageHeader;
        const size_t total = HotSwapImageHeader::HeaderSize + h.payloadSize;
        if (h.magic != HotSwapImageHeader::Magic || h.payloadSize == 0 || total > bootInfo.alternateAreaSize) {
            DEBUG("EL2: hot swap: bad image of the other instance (magic 0x%08x, payload 0x%x bytes)\n", h.magic, h.payloadSize);
            return;
        }

        // Then the payload, checking it
        u32 crc = 0xFFFFFFFFu;
        for (size_t offset = HotSwapImageHeader::HeaderSize; offset < total; offset += PageSize) {
            crc = CopyPage(dst + offset, src + offset, std::min(PageSize, total - offset), crc);
        }
        crc = ~crc;
        if (crc != h.payloadCrc32) {
            DEBUG("EL2: hot swap: the other instance's image is damaged (CRC 0x%08x, expected 0x%08x)\n", crc, h.payloadCrc32);
            return;
        }

        g_alternateImageAvailable = true;
        EmummcConfiguration cfg;
        std::memcpy(&cfg, h.emummcConfiguration, sizeof(cfg));
        DEBUG(
            "EL2: hot swap: other instance (%s, firmware 0x%08x, FS version %u) ready, %u bytes of kernel payload\n",
            h.isEmummc != 0 ? "emuMMC" : "sysMMC", h.targetFirmware, cfg.fsVersion, h.payloadSize
        );
    }

    bool HotSwap::IsAlternateImageAvailable()
    {
        return g_alternateImageAvailable;
    }

    const HotSwapImageHeader &HotSwap::GetAlternateImageHeader()
    {
        return g_alternateImageHeader;
    }

    bool HotSwap::IsAlternateInstanceRunning()
    {
        return g_alternateInstanceRunning;
    }

    bool HotSwap::ArmSwap()
    {
        const u32 other = 1 - RunningInstance();
        g_swapArmed = g_alternateImageAvailable && (g_instances[other].ramSaved || other == 1);
        DEBUG(
            "EL2: hot swap: instance %u %s at the next sleep\n", other,
            !g_swapArmed ? "can't come back" : g_instances[other].ramSaved ? "resumes" : "starts from scratch"
        );
        return g_swapArmed;
    }

    bool HotSwap::ArmSelfSwap(SelfSwapMode mode)
    {
        g_swapArmed = g_alternateImageAvailable;
        g_selfSwapMode = g_swapArmed ? mode : 0;
        constexpr const char *What[] = { "", "saves, restores and resumes", "saves and restores", "saves", "saves, restores and resumes (no replays)" };
        DEBUG("EL2: hot swap: instance %u %s itself at the next sleep\n", RunningInstance(), g_swapArmed ? What[mode] : "can't save");
        return g_swapArmed;
    }

    void HotSwap::OnSystemSuspend(const ExceptionStackFrame *frame)
    {
        const u32 running = RunningInstance(), other = 1 - running;
        InstanceState &state = g_instances[running];
        state.resumeEntrypoint = frame->ReadRegister(2);
        state.resumeArgument = frame->ReadRegister(3);
#if defined(PLATFORM_TEGRA_T210_NINTENDO) && THERMOSPHERE_SD_SELFTEST
        // The RAM swap's crew, started with the free memory report (see HandleCall), off before the deep sleep goes on
        ON_SCOPE_EXIT { platform::SdCard::StopConveyorCrew(); };
        platform::LogWakeState("going to sleep", false);
        if (g_fsSleepWatchdog) {
            platform::SetWatchdog(0);
            g_fsSleepWatchdog = false;
            DEBUG("EL2: hot swap: deep sleep reached, FS sleep watchdog off\n");
        }
#endif
        if (!g_swapArmed) {
            return;
        }
        g_swapArmed = false;

#if defined(PLATFORM_TEGRA_T210_NINTENDO) && THERMOSPHERE_SD_SELFTEST
        // The card is ours only if FS dropped its caches of it and powered it down (both instances use it)
        if (g_fsSleepResult != 0ul) {
            DEBUG("EL2: hot swap: FS kept the card (%ld), no switch\n", g_fsSleepResult.has_value() ? static_cast<s64>(*g_fsSleepResult) : -1l);
            platform::StatusScreenNote("FS kept the card: no switch", true);
            platform::StatusScreenOff();
            return;
        }
        const u32 selfMode = std::exchange(g_selfSwapMode, 0u);
        const bool self = selfMode != 0;
        const bool resume = self ? selfMode != SelfSwap_SaveOnly : g_instances[other].ramSaved;
        const u32 next = self ? running : other;
        DEBUG(
            "EL2: hot swap: instance %u goes to sleep (resumes at 0x%lx, x0 0x%lx), instance %u %s (self mode %u)\n", running,
            state.resumeEntrypoint, state.resumeArgument, next, resume ? "comes back" : "starts from scratch", selfMode
        );
        const HotSwap::FreeMemoryReport *const freeMemory = g_freeMemoryReport.has_value() ? &*g_freeMemoryReport : nullptr;
        switch (platform::SdCard::SwapRam(running, resume ? std::optional<u32>{next} : std::nullopt, freeMemory)) {
            case platform::SdCard::SwapResult_Done:
                state.ramSaved = !self;
                g_skipReplays = selfMode == SelfSwap_ResumeNoReplay;
                g_wakeAction = self ? (selfMode == SelfSwap_Resume || selfMode == SelfSwap_ResumeNoReplay ? WakeAction::ResumeSelf : WakeAction::None)
                                    : resume ? WakeAction::ResumeOther : WakeAction::StartOther;
                // The swap took long enough for the RTC alarm the sleeping instance set to come due: its interrupt
                // would wake the console right away, as a background wake, which the next instance does with the
                // screen off. Cleared, it sleeps until the power button (reading clears the PMIC's interrupts). The
                // same for the PMC's wake events: latched ones, and the Joy-Cons', which they signal on their rails'
                // lines (in the dark as well) when the sleep they were told about takes this long
                if (currentCoreCtx->IsBootCore()) {
                    platform::ClearPmicWakeInterrupts();
                    // The next instance right away, though: the RTC's tick wakes the console in a second, which it takes
                    // for a press of its power key (see NotePmicBusWrite)
                    platform::EnablePmicRtcTickWake();
                } else {
                    DEBUG("EL2: hot swap: deep sleep on core %u, PMIC wake interrupts left\n", currentCoreCtx->GetCoreId());
                }
                platform::QuietenWakeSources();
                break;
            case platform::SdCard::SwapResult_NotSaved:
                DEBUG("EL2: hot swap: no switch, instance %u wakes up as usual\n", running);
                break;
            case platform::SdCard::SwapResult_Lost:
                PANIC("EL2: hot swap: neither instance's RAM came back\n");
                break;
        }
#else
        static_cast<void>(other);
#endif
    }

    std::optional<std::pair<uintptr_t, u64>> HotSwap::OnWake()
    {
        const WakeAction action = std::exchange(g_wakeAction, WakeAction::None);
        // The kernel reports what's free for each sleep anew: a later sleep it says nothing about mustn't use this one's
        g_freeMemoryReport.reset();
#if defined(PLATFORM_TEGRA_T210_NINTENDO) && THERMOSPHERE_SD_SELFTEST
        platform::LogWakeState(action == WakeAction::None ? "woke" : "woke, swapping", true);
        platform::RestoreWakeSources();
        const bool autoWake = platform::RestorePmicRtcTickWake();
#else
        constexpr bool autoWake = false;
#endif
        {
            std::scoped_lock lk{g_powerKeyLieLock};
            g_powerKeyLie.armed = false;
        }
        if (action == WakeAction::None) {
            return {};
        }

        if (action == WakeAction::ResumeOther || action == WakeAction::ResumeSelf) {
            // Where its own deep sleep resumes, with what it put into the secure monitor back first
            if (action == WakeAction::ResumeOther) {
                g_alternateInstanceRunning = !g_alternateInstanceRunning;
            }
            InstanceState &state = g_instances[RunningInstance()];
            state.ramSaved = false;
            g_fsSleepResult.reset();
#if defined(PLATFORM_TEGRA_T210_NINTENDO)
            platform::SdCommandProxy::Reset();
#endif
            g_replayPending = !std::exchange(g_skipReplays, false);
            // Woken up by us: as by its power key
            if (autoWake) {
                std::scoped_lock lk{g_powerKeyLieLock};
                g_powerKeyLie = PowerKeyLie{.armed = true};
            }
            DEBUG(
                "EL2: hot swap: instance %u comes back at 0x%lx (x0 0x%lx), its secure monitor calls redone %s\n",
                RunningInstance(), state.resumeEntrypoint, state.resumeArgument, g_replayPending ? "at its first one" : "NOT"
            );

            // Watched on its way back as the other's boot is (see SampleAlternateBoot, HandleSecureMonitorCall): a
            // hang resets the console, our log on the SD card first; so far, there already
            g_alternateBootWatchdog = true;
            GenericTimer::SetTimeoutTicks(THERMOSPHERE_GET_SYSREG(cntfrq_el0));
            g_alternateBootStartTicks = GetTicks();
            g_alternateLogSaved = false;
            g_alternateSmcsLogged = 0;
            g_deviceWritesLogged = 0;
            g_alternateRandomSmcs = 0;
            g_lastGicSample = 0;
            for (u32 core = 0; core < MAX_CORE; core++) {
                g_lastSample[core] = 0;
                g_interruptCount[core] = 0;
                g_lastInterruptTicks[core] = 0;
            }
            // Its log to the SD card: once its FS has the card again (see HandleCall), or if it isn't up after 60s
            // (see SampleAlternateBoot); the card can't be brought up from here (its pins and I2C5 are as the wake
            // left them)
#if defined(PLATFORM_TEGRA_T210_NINTENDO)
            platform::SetWatchdog(AlternateBootWatchdogSeconds);
#endif
            g_resumeLogPending = true;
            g_watchingFreshBoot = false;
            return std::pair{state.resumeEntrypoint, state.resumeArgument};
        }

        // First: a hang anywhere from here on resets the console (log kept). Something seems to stop the watchdog on
        // the way (a try at its boot went black without a reset): every secure monitor call of its starts it again
        // (see HandleSecureMonitorCall), until something tells us it came up (DisarmAlternateBootWatchdog)
        g_instances[1] = {};
        g_alternateBootWatchdog = true;
        g_watchingFreshBoot = true;
        GenericTimer::SetTimeoutTicks(THERMOSPHERE_GET_SYSREG(cntfrq_el0));
        g_alternateBootStartTicks = GetTicks();
#if defined(PLATFORM_TEGRA_T210_NINTENDO)
        platform::SetWatchdog(AlternateBootWatchdogSeconds);
#endif

        // The kernel payload where the secure monitor puts it on coldboot, out to RAM (its first instructions run
        // with the MMU and caches off), checked again on the way
        const auto &h = g_alternateImageHeader;
        const uintptr_t src = GetAlternateAreaAddress() + HotSwapImageHeader::HeaderSize;
        u32 crc = 0xFFFFFFFFu;
        for (size_t offset = 0; offset < h.payloadSize; offset += PageSize) {
            crc = CopyPage(HotSwapImageHeader::KernelPayloadAddress + offset, src + offset, std::min<size_t>(PageSize, h.payloadSize - offset), crc);
        }
        crc = ~crc;
        if (crc != h.payloadCrc32) {
            PANIC("EL2: hot swap: the other instance's kernel payload is damaged (CRC 0x%08x, expected 0x%08x)\n", crc, h.payloadCrc32);
        }

        // The kernel carveouts as on coldboot: the secure monitor keeps the last instance's (its kernel sets its own)
        constexpr std::array<std::array<u64, 3>, 2> ColdbootCarveouts = {{ { 0, 0x80060000, 0x1FFE0000 }, { 1, 0, 0 } }};
        for (const auto &carveout : ColdbootCarveouts) {
            ExceptionStackFrame frame{};
            frame.x[0] = SetKernelCarveoutRegionFunctionId;
            frame.x[1] = carveout[0];
            frame.x[2] = carveout[1];
            frame.x[3] = carveout[2];
            traps::CallSmc1(&frame);
            if (frame.x[0] != 0) {
                PANIC("EL2: hot swap: the secure monitor refused kernel carveout %lu (%lu)\n", carveout[0], frame.x[0]);
            }
        }

#if defined(PLATFORM_TEGRA_T210_NINTENDO)
        platform::SdCommandProxy::Reset();
        // As after the boot chain: pins, then the boot reason, which its boot sysmodule takes from the PMIC (read over
        // I2C5, whose pins are among them), then the device clocks it left on
        platform::RestoreColdbootPinState();
        platform::ClearPmicWakeInterrupts();
        platform::RestoreColdbootClocks();
#endif
        g_fsSleepResult.reset();
        g_alternateInstanceRunning = true;
        DEBUG("EL2: hot swap: starting the other instance from scratch (%u bytes of kernel payload)\n", h.payloadSize);
#if defined(PLATFORM_TEGRA_T210_NINTENDO) && THERMOSPHERE_SD_SELFTEST
        // The PMC's and the PMIC's power settings the one that slept left for deep sleep, as on coldboot again
        platform::RestoreColdbootPowerState();
        // What it finds that the boot chain left otherwise
        platform::LogDeviceRegistersDiff();
        // So far, to the SD card: if anything resets the console from here on, the next boot shows it
        platform::SdCard::SaveLogFromScratch();
#endif
        return std::pair{HotSwapImageHeader::KernelPayloadAddress, 0ul};
    }

    void HotSwap::OnHeartbeat()
    {
        if (g_alternateBootWatchdog) {
            GenericTimer::SetTimeoutTicks(THERMOSPHERE_GET_SYSREG(cntfrq_el0));
        }
    }

    void HotSwap::DisarmAlternateBootWatchdog()
    {
        g_alternateBootWatchdog = false;
#if defined(PLATFORM_TEGRA_T210_NINTENDO)
        platform::SetWatchdog(0);
#endif
        DEBUG("EL2: hot swap: the other instance is up, watchdog off\n");
    }

    void HotSwap::WatchColdboot()
    {
        DEBUG("EL2: watching this coldboot (BOOT_WATCH): where the cores are every %lus, our log to the SD card if it hangs\n", SampleSeconds);
        g_watchingColdboot = true;
        g_alternateBootWatchdog = true;
        g_alternateBootStartTicks = GetTicks();
        GenericTimer::SetTimeoutTicks(THERMOSPHERE_GET_SYSREG(cntfrq_el0));
#if defined(PLATFORM_TEGRA_T210_NINTENDO)
        platform::SetWatchdog(AlternateBootWatchdogSeconds);
#endif
    }

    void HotSwap::EndColdbootWatch()
    {
        if (std::exchange(g_watchingColdboot, false) && g_alternateBootWatchdog) {
            DisarmAlternateBootWatchdog();
        }
    }

    void HotSwap::NoteSmcForwarded(const ExceptionStackFrame *frame, u32 smcId, u32 functionId)
    {
        // Not the power calls (PSCI), some of which only return on wake or never (CPU_SUSPEND, CPU_OFF)
        if (!g_alternateBootWatchdog || (functionId & 0xBFFFFF00) == 0x84000000) {
            return;
        }
        SmcInFlight &call = g_smcInFlight[currentCoreCtx->GetCoreId()];
        call.smcId = smcId;
        call.functionId = functionId;
        call.x1 = frame->x[1];
        call.x2 = frame->x[2];
        call.x3 = frame->x[3];
        __atomic_store_n(&call.start, GetTicks(), __ATOMIC_RELEASE);
    }

    void HotSwap::NoteSmcReturned()
    {
        __atomic_store_n(&g_smcInFlight[currentCoreCtx->GetCoreId()].start, 0, __ATOMIC_RELEASE);
    }

    void HotSwap::NoteDeviceWrite(uintptr_t address, size_t size, u32 value)
    {
        if (!g_alternateInstanceRunning) {
            return;
        }
        // Its first two minutes: its boot, and what its services do right after it's up
        const u64 elapsedMs = (GetTicks() - g_alternateBootStartTicks) * 1000 / THERMOSPHERE_GET_SYSREG(cntfrq_el0);
        if (elapsedMs >= 120'000) {
            return;
        }
        const u32 core = currentCoreCtx->GetCoreId();

        // The I2C controllers (Tegra X1): I2C1-4 at 0x7000C000, 0xC400, 0xC500, 0xC700; I2C5, 6 at 0x7000D000, 0xD100
        constexpr uintptr_t I2cBases[] = {0x7000C000, 0x7000C400, 0x7000C500, 0x7000C700, 0x7000D000, 0x7000D100};
        constexpr uintptr_t TxFifo = 0x50;
        std::optional<u32> i2c;
        for (u32 i = 0; i < std::size(I2cBases); i++) {
            if ((address & ~0xFFul) == I2cBases[i]) {
                i2c = i;
            }
        }

        std::scoped_lock lk{g_deviceLogLock};
        if (i2c.has_value() && (address & 0xFF) != TxFifo) {
            // Its FIFO, interrupt and configuration bookkeeping, around every packet: nothing to tell
            return;
        }
        // A resume: only its I2C traffic (what it reads from the PMIC on its way back)
        if (!i2c.has_value() && !g_watchingFreshBoot) {
            return;
        }
        if (i2c.has_value()) {
            /*
                A packet: generic header (protocol...), payload size - 1, I2C header (bits 9:0 the slave address as on
                the bus, bit 19 a read), then for a write the payload, 4 bytes a word
            */
            I2cPacket &packet = g_i2cPackets[*i2c];
            if (packet.count < std::size(packet.words)) {
                packet.words[packet.count] = value;
            }
            packet.count++;
            if (packet.count < 3) {
                return;
            }
            const u32 bytes = packet.words[1] + 1;
            const bool read = (packet.words[2] & BIT(19)) != 0;
            const u32 total = 3 + (read ? 0 : (bytes + 3) / 4);
            if (packet.count < total) {
                return;
            }

            char text[96];
            int n = std::sprintf(text, "I2C%u slave 0x%02x %s", *i2c + 1, (packet.words[2] & 0x3FF) >> 1, read ? "read" : "write");
            for (u32 b = 0; !read && b < bytes && b < 16 && 3 + b / 4 < std::size(packet.words); b++) {
                n += std::sprintf(text + n, " %02x", (packet.words[3 + b / 4] >> (8 * (b % 4))) & 0xFF);
            }
            if (read) {
                std::sprintf(text + n, " of %u bytes", bytes);
            }
            packet.count = 0;

            for (const auto &recent : packet.recent) {
                if (std::strcmp(text, recent) == 0) {
                    packet.repeats++;
                    return;
                }
            }
            if (g_deviceWritesLogged++ < MaxDeviceWritesLogged) {
                if (packet.repeats != 0) {
                    DEBUG("EL2: hot swap: (the I2C%u packets before, %u repeats)\n", *i2c + 1, packet.repeats);
                }
                DEBUG("EL2: hot swap: other instance at %lu ms (core %u): %s\n", elapsedMs, core, text);
            }
            std::strcpy(packet.recent[packet.next], text);
            packet.next = (packet.next + 1) % I2cPacketHistory;
            packet.repeats = 0;
            return;
        }

        if (g_deviceWritesLogged++ < MaxDeviceWritesLogged) {
            DEBUG("EL2: hot swap: other instance at %lu ms (core %u): write 0x%lx = 0x%x (%lu)\n", elapsedMs, core, address, value, size);
        }
    }

    void HotSwap::NoteDeviceWriteDone(uintptr_t address, u64 ticks)
    {
        const u64 us = ticks * 1'000'000 / THERMOSPHERE_GET_SYSREG(cntfrq_el0);
        if (us >= 1000) {
            DEBUG("EL2: core %u: device write to 0x%lx took %lu us\n", currentCoreCtx->GetCoreId(), address, us);
        }
    }

    void HotSwap::NotePmicBusWrite(uintptr_t offset, u32 value)
    {
        if (offset != I2cTxPacketFifo) {
            return;
        }

        // A packet, as in NoteDeviceWrite: generic header, payload size - 1, I2C header (bits 9:0 the slave address as on
        // the bus, bit 19 a read), then for a write the payload, 4 bytes a word (a register write: its first byte)
        std::scoped_lock lk{g_powerKeyLieLock};
        PowerKeyLie &lie = g_powerKeyLie;
        if (lie.count < std::size(lie.words)) {
            lie.words[lie.count] = value;
        } else if (lie.count == std::size(lie.words)) {
            lie.firstPayloadByte = static_cast<u8>(value);
        }
        lie.count++;
        if (lie.count < std::size(lie.words)) {
            return;
        }
        const u32 bytes = lie.words[1] + 1;
        const bool read = (lie.words[2] & BIT(19)) != 0;
        const u32 total = std::size(lie.words) + (read ? 0 : (bytes + 3) / 4);
        if (lie.count < total) {
            return;
        }
        if (((lie.words[2] & 0x3FF) >> 1) == PmicAddress) {
            if (read) {
                lie.pendingRead = bytes == 1 ? std::optional<u8>{lie.lastRegister} : std::nullopt;
#if defined(PLATFORM_TEGRA_T210_NINTENDO) && THERMOSPHERE_SD_SELFTEST
                // Its answer may be ours to say (see FilterPmicBusRead): the bus's reads trapped until it's read, only
                // then (Horizon's other PMIC accesses, its boot's and its shutdown's among them, go to it as they are)
                const u8 reg = lie.pendingRead.value_or(0);
                const bool menu = reg == PmicOnOffIrq && g_alternateImageAvailable && !g_swapArmed && !g_alternateBootWatchdog &&
                                  platform::IsVolumeDownHeld();
                if (!lie.readsTrapped && ((lie.armed && (reg == PmicIrqTop || reg == PmicOnOffIrq)) || menu)) {
                    lie.readsTrapped = true;
                    platform::SetPmicBusReadsTrapped(true);
                }
#endif
            } else {
                lie.lastRegister = lie.firstPayloadByte;
            }
        }
        lie.count = 0;
    }

    u32 HotSwap::FilterPmicBusRead(uintptr_t offset, u32 value)
    {
        if (offset != I2cRxFifo) {
            return value;
        }

        std::optional<u8> reg;
        {
            std::scoped_lock lk{g_powerKeyLieLock};
            PowerKeyLie &lie = g_powerKeyLie;
            reg = std::exchange(lie.pendingRead, std::nullopt);
#if defined(PLATFORM_TEGRA_T210_NINTENDO) && THERMOSPHERE_SD_SELFTEST
            if (std::exchange(lie.readsTrapped, false)) {
                platform::SetPmicBusReadsTrapped(false);
            }
#endif
            if (lie.armed && reg.has_value()) {
                if (*reg == PmicIrqTop && !lie.irqTopSaid) {
                    lie.irqTopSaid = true;
                    DEBUG("EL2: hot swap: PMIC interrupts read: 0x%x, said 0x%x (its power key)\n", value & 0xFF, IrqTopOnOff);
                    value = (value & ~0xFFu) | IrqTopOnOff;
                } else if (*reg == PmicOnOffIrq && !lie.onOffIrqSaid) {
                    lie.onOffIrqSaid = true;
                    DEBUG("EL2: hot swap: PMIC on/off interrupts read: 0x%x, said 0x%x (its power key)\n", value & 0xFF, OnOffIrqPowerKey);
                    value = (value & ~0xFFu) | OnOffIrqPowerKey;
                }
                lie.armed = !(lie.irqTopSaid && lie.onOffIrqSaid);
                return value;
            }
        }

#if defined(PLATFORM_TEGRA_T210_NINTENDO) && THERMOSPHERE_SD_SELFTEST
        // Its power key pressed with volume down held: the guest menu instead (see GuestMenu), Horizon stopped in the
        // middle of this very read; what the menu's presses left in the PMIC goes, so the menu never happened to it.
        // The other instance chosen (the switch armed, see ArmSwap): a press of the power button for Horizon, as its
        // power button service tells it (ams.mitm's bpc mitm asks us, see SleepRequest); Horizon sleeps and the
        // instances switch. (Horizon, awake, ignores power key presses said through the PMIC's registers alone.)
        if (reg == PmicOnOffIrq) {
            DEBUG("EL2: hot swap: PMIC on/off interrupts read: 0x%x, volume down %sheld\n", value & 0xFF, platform::IsVolumeDownHeld() ? "" : "not ");
        }
        if (reg == PmicOnOffIrq && (value & OnOffIrqPowerKey) != 0 && g_alternateImageAvailable && !g_swapArmed &&
            !g_alternateBootWatchdog && platform::IsVolumeDownHeld()) {
            const bool switching = GuestMenu::Run(RunningInstance(), g_alternateImageHeader.isEmummc != 0 ? 1 : 0, &HotSwap::ArmSwap);
            static_cast<void>(platform::ReadPmicRegisterLive(PmicOnOffIrq));
            if (switching) {
                g_sleepRequested = true;
            }
            return value & ~static_cast<u32>(OnOffIrqPowerKey);
        }
#endif
        return value;
    }

    void HotSwap::SampleAlternateBoot(const ExceptionStackFrame *frame, u32 irqId)
    {
#if defined(PLATFORM_TEGRA_T210_NINTENDO) && THERMOSPHERE_SD_SELFTEST
        // Development aid: FS silent for FsSleepHangSeconds on its way to sleep: our log to the SD card (as Horizon has
        // it), before the watchdog resets the console
        if (g_fsSleepWatchdog &&
            (GetTicks() - __atomic_load_n(&g_fsLastMessageTicks, __ATOMIC_RELAXED)) >= FsSleepHangSeconds * THERMOSPHERE_GET_SYSREG(cntfrq_el0) &&
            !__atomic_exchange_n(&g_fsHangSaved, true, __ATOMIC_ACQ_REL)) {
            platform::SetWatchdog(60);
            DEBUG("EL2: hot swap: FS silent for %lus on its way to sleep (core %u, pc 0x%lx), saving our log\n",
                  FsSleepHangSeconds, currentCoreCtx->GetCoreId(), frame->elr_el2);
            const u64 saved = platform::SdCard::SaveLogLive();
            DEBUG("EL2: hot swap: log saved: %lu\n", saved);
            static_cast<void>(platform::SdCard::SaveLogLive());
            platform::SetWatchdog(5);
        }
#endif
        if (!g_alternateBootWatchdog) {
            return;
        }
        const u64 frequency = THERMOSPHERE_GET_SYSREG(cntfrq_el0);
        const u64 elapsed = GetTicks() - g_alternateBootStartTicks;
        const u64 sample = elapsed / (SampleSeconds * frequency);
        const u32 core = currentCoreCtx->GetCoreId();
        g_interruptCount[core]++;
        if (irqId < 256) {
            __atomic_fetch_or(&g_interruptsSeen[irqId / 32], BIT(irqId % 32), __ATOMIC_RELAXED);
        }
        if ((frame->spsr_el2 & 0xF) == 0) {
            g_lastUserPc[core] = frame->elr_el2;
            g_lastUserTtbr0[core] = THERMOSPHERE_GET_SYSREG(ttbr0_el1);
        }
        const u64 now = GetTicks();
        const u64 previous = __atomic_exchange_n(&g_lastInterruptTicks[core], now, __ATOMIC_RELAXED);
        if (previous != 0 && (now - previous) * 1000 / frequency >= InterruptGapMs) {
            DEBUG(
                "EL2: hot swap: core %u took no interrupt from %lu to %lu ms (then at pc 0x%lx, now at 0x%lx, irq %u)\n",
                core, (previous - g_alternateBootStartTicks) * 1000 / frequency, (now - g_alternateBootStartTicks) * 1000 / frequency,
                g_lastInterruptPc[core], frame->elr_el2, irqId
            );
            // Where it went on: the instructions there (the one before it is likely what stalled, a device access) and
            // its registers (that access's address among them)
            u32 code[4] = {};
            const size_t read = GuestReadMemory(frame->elr_el2 - 8, sizeof(code), code);
            DEBUG(
                "EL2: hot swap: core %u code at pc-8 (%lu bytes read): %08x %08x [%08x] %08x; far_el1 0x%lx\n",
                core, read, code[0], code[1], code[2], code[3], THERMOSPHERE_GET_SYSREG(far_el1)
            );
            for (u32 r = 0; r < 31; r += 8) {
                DEBUG(
                    "EL2: hot swap: core %u x%u..: %lx %lx %lx %lx %lx %lx %lx %lx\n", core, r,
                    frame->x[r], frame->x[r + 1], frame->x[r + 2], frame->x[r + 3], frame->x[r + 4], frame->x[r + 5],
                    frame->x[r + 6], r + 7 < 31 ? frame->x[r + 7] : frame->sp_el0
                );
            }
        }
        g_lastInterruptPc[core] = frame->elr_el2;

        // A core the secure monitor never came back to (it stopped on an error of its own): the call it was in, and our
        // log to the SD card without that core
        [[maybe_unused]] u32 stuckCores = 0;
        for (u32 other = 0; other < MAX_CORE; other++) {
            const u64 start = __atomic_load_n(&g_smcInFlight[other].start, __ATOMIC_ACQUIRE);
            if (other != core && start != 0 && (GetTicks() - start) * 1000 / frequency >= StuckSmcMs) {
                const SmcInFlight &call = g_smcInFlight[other];
                DEBUG(
                    "EL2: hot swap: core %u stuck in the secure monitor since %lu ms: smc #%u 0x%08x x1 0x%lx x2 0x%lx x3 0x%lx\n",
                    other, (start - g_alternateBootStartTicks) * 1000 / frequency, call.smcId, call.functionId,
                    call.x1, call.x2, call.x3
                );
                stuckCores |= BIT(other);
            }
        }
#if defined(PLATFORM_TEGRA_T210_NINTENDO) && THERMOSPHERE_SD_SELFTEST
        if (stuckCores != 0) {
            SaveAlternateBootLog("lost a core to the secure monitor", stuckCores);
            return;
        }
#endif
        if (sample != 0 && sample != g_lastSample[core]) {
            g_lastSample[core] = sample;
            DEBUG(
                "EL2: hot swap: other instance at %lu s, core %u: pc 0x%lx spsr 0x%lx ttbr0 0x%lx vbar 0x%lx contextidr %lu; "
                "%lu interrupts so far, this one %u; %u smcs logged, %u counted, last 0x%lx x1 0x%lx\n",
                sample * SampleSeconds, core, frame->elr_el2, frame->spsr_el2, THERMOSPHERE_GET_SYSREG(ttbr0_el1),
                THERMOSPHERE_GET_SYSREG(vbar_el1), THERMOSPHERE_GET_SYSREG(contextidr_el1),
                g_interruptCount[core], irqId, g_alternateSmcsLogged, g_alternateRandomSmcs, g_lastAlternateSmc,
                g_lastAlternateSmcArgument
            );
            // Its call chain (frame pointers: the kernel keeps them, so do most of Horizon's processes), lr first
            {
                char chain[160];
                int length = sprintf(chain, "lr 0x%lx", frame->x[30]);
                u64 fp = frame->x[29];
                for (u32 i = 0; i < 8 && fp != 0 && (fp & 0xF) == 0; i++) {
                    u64 record[2] = {};
                    if (GuestReadMemory(fp, sizeof(record), record) != sizeof(record)) {
                        break;
                    }
                    length += sprintf(chain + length, " 0x%lx", record[1]);
                    fp = record[0];
                }
                DEBUG("EL2: hot swap: core %u calls: %s\n", core, chain);
            }
            DEBUG(
                "EL2: hot swap: core %u last interrupted user code: pc 0x%lx ttbr0 0x%lx\n",
                core, g_lastUserPc[core], g_lastUserTtbr0[core]
            );

            // All its cores idle in the scheduler so far: its threads wait, likely for a device interrupt. Once per
            // sample: the shared interrupts as it sees them (enabled, pending, active), as the physical distributor
            // has them, and which ones we took at all since it started
            if (__atomic_exchange_n(&g_lastGicSample, sample, __ATOMIC_RELAXED) != sample) {
                VirtualGic &vgic = currentCoreCtx->GetCurrentVCpu()->GetGuest().GetVirtualGic();
                volatile auto *const gicd = reinterpret_cast<volatile GicV2Distributor *>(MemoryMap::gicdVa);
                for (u32 i = 1; i < 8; i++) {
                    DEBUG(
                        "EL2: hot swap: irqs %3u-%3u: guest enabled 0x%08x pending 0x%08x active 0x%08x; "
                        "physical enabled 0x%08x pending 0x%08x active 0x%08x; taken 0x%08x\n",
                        32 * i, 32 * i + 31, vgic.ReadGicdRegister(0x100 + 4 * i, 4), vgic.ReadGicdRegister(0x200 + 4 * i, 4),
                        vgic.ReadGicdRegister(0x300 + 4 * i, 4), gicd->isenabler[i], gicd->ispendr[i], gicd->isactiver[i],
                        g_interruptsSeen[i]
                    );
                }
            }
        }
#if defined(PLATFORM_TEGRA_T210_NINTENDO) && THERMOSPHERE_SD_SELFTEST
        // A boot from scratch silent long enough that the watchdog (restarted by its calls) is about to reset the
        // console: the log first (a call another core makes meanwhile can be later than now)
        const u64 lastCall = std::max(__atomic_load_n(&g_lastAlternateSmcTicks, __ATOMIC_RELAXED), g_alternateBootStartTicks);
        if ((g_watchingFreshBoot || g_watchingColdboot) && lastCall < now && now - lastCall >= AlternateBootSilentSeconds * frequency) {
            SaveAlternateBootLog("made no secure monitor call for a while");
        } else if ((g_watchingFreshBoot || g_watchingColdboot) && elapsed >= AlternateBootLogSaveTicks()) {
            SaveAlternateBootLog("isn't up after 60s");
        }
#endif
    }

    bool HotSwap::HandleSecureMonitorCall(ExceptionStackFrame *frame, u32 smcId, u32 functionId)
    {
        // A resumed instance's first call on core 3 that isn't a power one (PSCI): what it put into the secure monitor,
        // first. Core 3: the secure monitor takes the user ones (the keyslots) from there only (spl's), else it panics
        if (g_replayPending && currentCoreCtx->GetCoreId() == 3 && (functionId & 0xBFFFFF00) != 0x84000000 &&
            __atomic_exchange_n(&g_replayPending, false, __ATOMIC_ACQ_REL)) {
            DEBUG("EL2: hot swap: redoing its secure monitor calls before smc #%u 0x%08x\n", smcId, functionId);
            ReplaySecureMonitorCalls(g_instances[RunningInstance()]);
        }
        // The first ones, to see how far its boot gets, but for the kernel's random numbers and register accesses and
        // the user crypto ones (hundreds of them, early on), only counted, and the log lines (their text is logged);
        // with the time since it started, in ms.
        constexpr u32 GenerateRandomBytesKernelFunctionId = 0xC3000005;
        constexpr u32 ReadWriteRegisterFunctionId = 0xC3000008;
        constexpr u32 UserCryptoFunctionId = 0xC3000007;
        constexpr u32 HotSwapLogFunctionId = 0xC6000012;

        // What a resume after the other instance ran redoes (see OnWake): the last call for each keyslot, carveout
        {
            RecordedCall *slot = nullptr;
            InstanceState &state = g_instances[RunningInstance()];
            if (smcId == 0 && (functionId == LoadAesKeyFunctionId || functionId == LoadPreparedAesKeyFunctionId)) {
                slot = frame->ReadRegister(1) < std::size(state.keySlots) ? &state.keySlots[frame->ReadRegister(1)] : nullptr;
            } else if (smcId == 1 && functionId == SetKernelCarveoutRegionFunctionId) {
                slot = frame->ReadRegister(1) < std::size(state.carveouts) ? &state.carveouts[frame->ReadRegister(1)] : nullptr;
            }
            if (slot != nullptr) {
                slot->valid = true;
                slot->smcId = smcId;
                std::memcpy(slot->x, frame->x, sizeof(slot->x));
            }
        }

        // The booted instance: watched only when it resumes (see OnWake) or with BOOT_WATCH (see WatchColdboot); its
        // coldboot's calls are in the boot profile (see BootProfile::NoteSmc)
        if (!g_alternateInstanceRunning && !g_alternateBootWatchdog) {
            return false;
        }

#if defined(PLATFORM_TEGRA_T210_NINTENDO)
        // Not forever: a boot that keeps calling us but never comes up (black screen, no USB) gets reset as well
        if (g_alternateBootWatchdog && GetTicks() - g_alternateBootStartTicks < AlternateBootMaxTicks()) {
            platform::SetWatchdog(AlternateBootWatchdogSeconds);
            __atomic_store_n(&g_lastAlternateSmcTicks, GetTicks(), __ATOMIC_RELAXED);
        }
#endif

        // As above, but for the kernel's register accesses outside the memory controller's SMMU registers (the many
        // ones at boot): logged (the EMC's among them, should its clock be changed)
        g_lastAlternateSmc = (static_cast<u64>(smcId) << 32) | functionId;
        g_lastAlternateSmcArgument = frame->ReadRegister(1);
        // (its kernel's flood of SMMU register writes is over after 4s: from then on, all are logged)
        const bool smmuAccess = functionId == ReadWriteRegisterFunctionId && (frame->ReadRegister(1) & ~0xFFFul) == 0x70019000 &&
                                GetTicks() - g_alternateBootStartTicks < 4 * THERMOSPHERE_GET_SYSREG(cntfrq_el0);
        if ((smcId == 1 && (functionId == GenerateRandomBytesKernelFunctionId || smmuAccess)) ||
            (smcId == 0 && functionId == UserCryptoFunctionId)) {
            g_alternateRandomSmcs++;
        } else if (functionId != HotSwapLogFunctionId && g_alternateSmcsLogged < MaxAlternateSmcsLogged) {
            g_alternateSmcsLogged++;
            DEBUG(
                "EL2: hot swap: other instance at %lu ms (core %u, %u counted): smc #%u 0x%08x x1 0x%lx x2 0x%lx x3 0x%lx\n",
                (GetTicks() - g_alternateBootStartTicks) * 1000 / THERMOSPHERE_GET_SYSREG(cntfrq_el0), currentCoreCtx->GetCoreId(),
                g_alternateRandomSmcs, smcId, functionId, frame->ReadRegister(1), frame->ReadRegister(2), frame->ReadRegister(3)
            );
        }

#if defined(PLATFORM_TEGRA_T210_NINTENDO) && THERMOSPHERE_SD_SELFTEST
        // It asks for a reboot or a shutdown (secure monitor configuration items ExosphereNeedsReboot,
        // ExosphereNeedsShutdown), its boot sysmodule is about to power off or reboot (our build of it says so first,
        // with a configuration item of 0x6 << 28: see its NotifyHypervisorOfPowerOff), or it isn't up after 60s: our
        // log to the SD card first
        const u64 item = frame->ReadRegister(1);
        if (smcId == 0 && functionId == SetConfigUserFunctionId && (item == 65001 || item == 65002)) {
            SaveAlternateBootLog("asks for a reboot or a shutdown");
        } else if (smcId == 0 && functionId == GetConfigUserFunctionId && (item >> 28) == 0x6 && item <= 0xFFFFFFFFu) {
            DEBUG(
                "EL2: hot swap: its boot sysmodule %s from line %lu of the file with name sum 0x%02lx\n",
                (item & BIT(24)) != 0 ? "reboots" : "powers off", item & 0xFFFF, (item >> 16) & 0xFF
            );
            SaveAlternateBootLog("powers off from its boot sysmodule");
        } else if (g_alternateBootWatchdog && GetTicks() - g_alternateBootStartTicks >= AlternateBootLogSaveTicks()) {
            SaveAlternateBootLog("isn't up after 60s");
        }
#endif

        // From here on, what only the other instance gets answered
        if (!g_alternateInstanceRunning) {
            return false;
        }
        EmummcConfiguration cfg;
        std::memcpy(&cfg, g_alternateImageHeader.emummcConfiguration, sizeof(cfg));
        const bool emummcActive = cfg.type != 0;

        if ((smcId == 0 && functionId == GetConfigUserFunctionId) || (smcId == 1 && functionId == GetConfigKernelFunctionId)) {
            const u64 item = frame->ReadRegister(1);
            if (item != ExosphereAllowCalWritesConfigItem && item != ExosphereEmummcTypeConfigItem) {
                return false;
            }

            // Writing the calibration data (PRODINFO) is allowed on an emuMMC. On the sysMMC, exosphere has a
            // setting for it, which is only known for the booted instance: we say no, which is its default.
            frame->WriteRegister(0, 0);
            frame->WriteRegister(1, emummcActive ? 1 : 0);
            return true;
        } else if (functionId == GetEmummcConfigFunctionId) {
            frame->WriteRegister(0, GetEmummcConfig(frame, cfg));
            return true;
        } else if (smcId == 0 && functionId == SetConfigUserFunctionId && frame->ReadRegister(1) == ExosphereApiVersionConfigItem) {
            // The booted instance set it (both run the same firmware, see LoadAlternateImage): its boot sysmodule
            // aborts if refused. That one is running: its boot made it this far
            DEBUG("EL2: hot swap: the other instance's boot sysmodule is up\n");
            frame->WriteRegister(0, 0);
            return true;
        }

        return false;
    }

    void HotSwap::HandleCall(ExceptionStackFrame *frame, u32 functionId)
    {
        // Note: these go through the function and not the DEBUG macro on purpose, as the guests' consoles do
        switch (functionId) {
            case FsSleepFunctionId:
                g_fsSleepResult = frame->ReadRegister(1);
                DebugLog("EL2: hot swap: FS on its way to sleep, result 0x%lx\n", *g_fsSleepResult);
#if defined(PLATFORM_TEGRA_T210_NINTENDO) && THERMOSPHERE_SD_SELFTEST
                if (g_swapArmed) {
                    char text[64];
                    std::sprintf(text, "FS: card %s (0x%lx)", *g_fsSleepResult == 0 ? "released" : "KEPT", *g_fsSleepResult);
                    platform::StatusScreenNote(text, *g_fsSleepResult != 0);
                    // The switch is on: the cores Horizon turns off next help with the RAM swap (see OnSystemSuspend)
                    if (*g_fsSleepResult == 0) {
                        platform::SdCard::HireConveyorCrew();
                    }
                }
#endif
                break;
            case FsWakeFunctionId:
                g_fsSleepResult.reset();
                DebugLog("EL2: hot swap: FS woke up, result 0x%lx\n", frame->ReadRegister(1));
#if defined(PLATFORM_TEGRA_T210_NINTENDO) && THERMOSPHERE_SD_SELFTEST
                // A sleep that didn't happen after all: no crew for it
                platform::SdCard::StopConveyorCrew();
                // A resumed instance: how its wake went, to the SD card now that its FS has the card again; it's up
                if (std::exchange(g_resumeLogPending, false)) {
                    DebugLog("EL2: hot swap: saving the resume's log: %lu\n", platform::SdCard::SaveLogLive());
                }
                if (g_alternateBootWatchdog && !g_watchingFreshBoot) {
                    DisarmAlternateBootWatchdog();
                }
#endif
                break;
            case LogFunctionId: {
                char text[6 * sizeof(u64) + 1] = {};
                for (u32 i = 0; i < 6; i++) {
                    const u64 chunk = frame->ReadRegister(1 + i);
                    std::memcpy(text + i * sizeof(u64), &chunk, sizeof(u64));
                }
                DebugLog("[FS] %s\n", text);
#if defined(PLATFORM_TEGRA_T210_NINTENDO) && THERMOSPHERE_SD_SELFTEST
                if (g_swapArmed) {
                    // Development aid: FS stuck on its way to sleep: see SampleAlternateBoot
                    __atomic_store_n(&g_fsLastMessageTicks, GetTicks(), __ATOMIC_RELAXED);
                    platform::SetWatchdog(FsSleepWatchdogSeconds);
                    g_fsSleepWatchdog = true;
                }
                // A boot from scratch whose FS calls us: up, as far as the watchdog goes (see OnWake)
                if (g_alternateBootWatchdog && g_watchingFreshBoot) {
                    g_watchingFreshBoot = false;
                    DisarmAlternateBootWatchdog();
                }
#endif
                break;
            }
            case FreeMemoryFunctionId:
                g_freeMemoryReport = FreeMemoryReport{
                    .bitmapAddress = frame->ReadRegister(1),
                    .base = frame->ReadRegister(2),
                    .blockSize = frame->ReadRegister(3),
                    .numBlocks = frame->ReadRegister(4),
                };
                break;
            case SleepRequestFunctionId: {
                const bool requested = g_sleepRequested.exchange(false);
                if (requested) {
                    DEBUG("EL2: hot swap: ams.mitm told to press the power button\n");
                }
                frame->WriteRegister(1, requested ? 1 : 0);
                break;
            }
            case NoteFunctionId: {
                char tag[sizeof(u64) + 1] = {};
                const u64 chunk = frame->ReadRegister(1);
                std::memcpy(tag, &chunk, sizeof(u64));
                DEBUG(
                    "EL2: note from process %lu: %s 0x%lx 0x%lx 0x%lx\n", THERMOSPHERE_GET_SYSREG(contextidr_el1) & 0xFFFFFFFFul, tag,
                    frame->ReadRegister(2), frame->ReadRegister(3), frame->ReadRegister(4)
                );
                break;
            }
            default:
                break;
        }

        frame->WriteRegister(0, 0);
    }

    std::optional<u64> HotSwap::GetFsSleepResult()
    {
        return g_fsSleepResult;
    }

}
