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

#include "hvisor_traps_smc.hpp"
#include "hvisor_traps_psci.hpp"
#include "../hvisor_core_context.hpp"
#include "../hvisor_guest.hpp"
#include "../hvisor_guest_mailbox.hpp"
#include "../hvisor_guest_display.hpp"
#include "../hvisor_guest_pause.hpp"
#include "../hvisor_hot_swap.hpp"
#include "../hvisor_memory_map.hpp"
#include "../cpu/hvisor_cpu_caches.hpp"
#include "../cpu/hvisor_cpu_sysreg_general.hpp"
#include "../hvisor_boot_info.hpp"

#include "../hvisor_debug_manager.hpp"
#if THERMOSPHERE_SCREEN_LOG
#include "../hvisor_guest_memory.hpp"
#endif
#if THERMOSPHERE_SD_SELFTEST
#include "../platform/tegra/hvisor_sd_card.hpp"
#include "../platform/hvisor_platform.hpp"
#endif

namespace {

    void CpuOnHook(ams::hvisor::ExceptionStackFrame *frame)
    {
        // Note: preserve contexId which is passed by EL3, we'll save it later
        // Note: full affinity mask in x1. We assume there's only one cluster

        // Note: not safe if called concurrently for the same target core
        // But I guess sane code would call it with the same ep,ctxId values anyway...
        u32 cpuId = frame->ReadRegister<u32>(1);
        uintptr_t ep = frame->ReadRegister(2);
        // x3 is contextId
        if (cpuId < MAX_CORE) {
            auto &ctx = ams::hvisor::CoreContext::GetInstanceFor(cpuId);
            ctx.SetKernelEntrypoint(ep);
            frame->WriteRegister(2, ams::hvisor::MemoryMap::GetStartPa() + 4); //FIXME
        }
        ams::hvisor::cpu::dmb();
    }

    inline void CpuOffHook()
    {
        ams::hvisor::DebugManager::GetInstance().ReportEvent(ams::hvisor::DebugEventInfo::CoreOff);
        ams::hvisor::cpu::dmb();
    }

    void CpuSuspendHook(ams::hvisor::ExceptionStackFrame *frame, size_t epIdx)
    {
        // We may trigger warmboot, depending on powerState (x1 or default value).
        // If we do, nothing in the temp region survives, and we have to boot again as the boot core would.
        uintptr_t ep = frame->ReadRegister(epIdx);
        DEBUG(
            "EL2 [core %u]: suspend, power state 0x%lx, resumes at 0x%lx (tick %lu)\n",
            ams::hvisor::currentCoreCtx->GetCoreId(), frame->ReadRegister(1), ep, THERMOSPHERE_GET_SYSREG(cntpct_el0)
        );
        ams::hvisor::currentCoreCtx->SetKernelEntrypoint(ep, true);
        frame->WriteRegister(epIdx, ams::hvisor::MemoryMap::GetStartPa());

        ams::hvisor::cpu::dmb();
    }

#if THERMOSPHERE_SCREEN_LOG
    /*
        The screen log draws in the bootloader's framebuffer, which the display controller reads directly.
        Early on, the kernel points every device at an empty IOMMU address space, which blanks the screen
        long before anything else would show. Pretend that happened for the display controller (the kernel
        reads back what it wrote, through the same call), until it is attached for real, when Horizon
        takes the display over.
    */
    bool HandleDisplayAsidAccess(ams::hvisor::ExceptionStackFrame *frame)
    {
        constexpr uintptr_t mcAddress = 0x70019000ul;
        constexpr uintptr_t displayAsidRegisters[] = { mcAddress + 0x240, mcAddress + 0x244, mcAddress + 0xA88 };

        struct ShadowRegister {
            bool active = true;
            bool written = false;
            u32 detachedValue = 0;
            u32 value = 0;
        };
        static ShadowRegister shadows[std::size(displayAsidRegisters)];

        const uintptr_t address = frame->x[1];
        const u32 mask = static_cast<u32>(frame->x[2]);
        const u32 value = static_cast<u32>(frame->x[3]);

        size_t i = 0;
        while (i < std::size(displayAsidRegisters) && displayAsidRegisters[i] != address) {
            i++;
        }
        if (i == std::size(displayAsidRegisters) || !shadows[i].active || (mask == 0 && !shadows[i].written)) {
            return false;
        }

        ShadowRegister &shadow = shadows[i];
        const u32 out = mask != ~0u ? shadow.value : 0;
        if (mask != 0) {
            const u32 newValue = (out & ~mask) | (value & mask);
            if (!shadow.written) {
                shadow.written = true;
                shadow.detachedValue = newValue;
            } else if (newValue != shadow.detachedValue) {
                // Attached for real
                shadow.active = false;
                return false;
            }
            shadow.value = newValue;
        }

        frame->x[0] = 0;
        frame->x[1] = out;
        return true;
    }
#endif

}
namespace ams::hvisor::traps {

    void CallSmcIndirect(ExceptionStackFrame *frame, u32 smcId) {
        if (AMS_LIKELY(smcId == 0)) {
            CallSmc0(frame);
        } else if (smcId == 1) {
            CallSmc1(frame);
        } else {
            // Need to do self-modifying code here
            // Assume num < 16 to avoid a VLA and save some instructions
            size_t num = callSmcTemplateSize / 4;
            u32 codebuf[16];

            std::copy(callSmcTemplate, callSmcTemplate + num, codebuf);
            codebuf[callSmcTemplateInstructionOffset / 4] |= smcId << 5;

            cpu::HandleSelfModifyingCodePoU(codebuf, sizeof(codebuf));
            reinterpret_cast<decltype(&CallSmc0)>(codebuf)(frame);
        }
    }

    void HandleSmc(ExceptionStackFrame *frame, cpu::ExceptionSyndromeRegister esr)
    {
        // Only the primary guest gets to talk to the secure monitor
        if (!currentCoreCtx->GetCurrentVCpu()->GetGuest().IsPrimary()) {
            HandleSecondaryGuestServiceCall(frame);
            frame->SkipInstruction(4);
            return;
        }

        // TODO: Arm PSCI 0.2+ stuff
        u32 smcId = esr.iss;

        // Note: don't differenciate PSCI calls by smc immediate since HOS uses #1 for that
        // Note: funcId is actually u32 according to Arm PSCI. Not sure what to do if x0>>32 != 0.
        // NN doesn't truncate, Arm TF does.
        // Note: clear NN ABI-breaking bits
        u32 funcId = frame->x[0] & ~0xFF00;

        // Messages to the secondary guest, its screen and keyboard, pausing us (see hvisor_guest_mailbox.hpp,
        // hvisor_guest_display.hpp, hvisor_guest_pause.hpp)
        Guest &caller = currentCoreCtx->GetCurrentVCpu()->GetGuest();
        if (GuestMailbox::IsMailboxFunction(funcId)) {
            GuestMailbox::HandleCall(frame, caller, funcId);
            frame->SkipInstruction(4);
            return;
        } else if (GuestDisplay::IsDisplayFunction(funcId)) {
            GuestDisplay::HandleCall(frame, caller, funcId);
            frame->SkipInstruction(4);
            return;
        } else if (GuestPause::IsPauseFunction(funcId)) {
            GuestPause::HandleCall(frame, caller, funcId);
            frame->SkipInstruction(4);
            return;
        } else if (caller.IsPrimary() && HotSwap::IsFsFunction(funcId)) {
            // From the code we put into FS, about the SD card (see hvisor_hot_swap.hpp)
            HotSwap::HandleFsCall(frame, funcId);
            frame->SkipInstruction(4);
            return;
        } else if (caller.IsPrimary() && HotSwap::HandleSecureMonitorCall(frame, smcId, funcId)) {
            // What the secure monitor would get wrong about the instance running (see hvisor_hot_swap.hpp)
            frame->SkipInstruction(4);
            return;
        }

#if defined(PLATFORM_TEGRA_T210_NINTENDO)
        // Our own additions to the configuration items exosphere answers to (65000 onwards are its own
        // extensions to Nintendo's). Exosphere rejects them, which tells whoever asks we aren't there.
        //  - 65100: "THMS" in the upper half, number of guests in the lower one;
        //  - 65101: size of the memory set aside for us and the secondary guests, at the top of DRAM,
        //    which the kernel has to keep its hands off;
        //  - 65102: how many characters the hypervisor has written to its log so far (guest consoles included);
        //  - 65103: bit 0 set if hot swap is on (see hvisor_hot_swap.hpp), bit 1 if the other instance is the one running;
        //  - 0x40000000 + N: characters 8N to 8N + 7 of its log (if still kept: see hvisor_debug_log.hpp);
        //  - 65104 (SD_SELFTEST builds): run the SD live read test (see SdCard::RunLiveTest), its result;
        //  - 65105 (SD_SELFTEST builds): run the SD live write test (see SdCard::RunLiveWriteTest), its result;
        //  - 65106, 65107 (SD_SELFTEST builds): run the RAM save test (see SdCard::RunRamSaveTest) on 256MB, on all
        //    of the primary guest's RAM; its result.
        //  - 65108 + N, N up to 7 (SD_SELFTEST builds): the SD sleep entry test's stage from the next deep sleep on
        //    (see SdCard::RunSleepEntryTest; 0: off, as on boot); the stage set.
        //  - 65116 (SD_SELFTEST builds): the instances switch at the next deep sleep (see HotSwap::ArmSwap); 1 if they will.
        //  - 65117 (SD_SELFTEST builds): the watchdog resets the console in 10s (see platform::SetWatchdog); 0.
        //  - 65118 (SD_SELFTEST builds): the other instance is up (see HotSwap::DisarmAlternateBootWatchdog); 0.
        //  - 65119, 65120 (SD_SELFTEST builds): the saved log of the other instance's boot, of the booted instance's
        //    coldboot, into our log (see SdCard::DumpSavedLog); its result.
        //  - 65121 (SD_SELFTEST builds, Tegra): the hot swap status screen up for 5s and off again, over Horizon's
        //    display (left off afterwards: a sleep and wake brings it back); 0.
        //  - 65122 (SD_SELFTEST builds, Tegra): what the primary guest's RAM holds (zero, uniform pages; how well
        //    it compresses), into our log (see SdCard::RunRamContentProbe); its result.
        //  - 65123, 65124, 65125 (SD_SELFTEST builds): the next deep sleep saves the running instance, then restores
        //    and resumes it, restores it, or only that (see HotSwap::ArmSelfSwap); 1 if it will.
        constexpr u32 getConfigUserFunctionId   = 0xC3000002; // smc #0
        constexpr u32 getConfigKernelFunctionId = 0xC3000004; // smc #1
        constexpr u64 hypervisorInfoConfigItem  = 65100;
        constexpr u64 reservedMemoryConfigItem  = 65101;
        constexpr u64 logSizeConfigItem         = 65102;
        constexpr u64 logChunkConfigItems       = 0x40000000;
        [[maybe_unused]] constexpr u64 sdLiveTestConfigItem = 65104;
        [[maybe_unused]] constexpr u64 sdLiveWriteTestConfigItem = 65105;
        [[maybe_unused]] constexpr u64 ramSaveTestConfigItem = 65106;
        [[maybe_unused]] constexpr u64 ramSaveAllTestConfigItem = 65107;
        [[maybe_unused]] constexpr u64 sleepEntryTestStageConfigItem = 65108;
        [[maybe_unused]] constexpr u64 alternateBootConfigItem = 65116;
        [[maybe_unused]] constexpr u64 watchdogTestConfigItem = 65117;
        [[maybe_unused]] constexpr u64 alternateUpConfigItem = 65118;
        [[maybe_unused]] constexpr u64 dumpAlternateLogConfigItem = 65119;
        [[maybe_unused]] constexpr u64 dumpColdbootLogConfigItem = 65120;
        [[maybe_unused]] constexpr u64 statusScreenTestConfigItem = 65121;
        [[maybe_unused]] constexpr u64 ramContentProbeConfigItem = 65122;
        [[maybe_unused]] constexpr u64 selfSwapConfigItem = 65123;
        constexpr u64 invalidArgumentResult     = 2;
        if ((smcId == 0 && funcId == getConfigUserFunctionId) || (smcId == 1 && funcId == getConfigKernelFunctionId)) {
            const u64 item = frame->x[1];
            bool handled = true;
            if (item == hypervisorInfoConfigItem) {
                frame->x[0] = 0;
                frame->x[1] = (0x534D4854ul << 32) | Guest::GetCount();
            } else if (item == reservedMemoryConfigItem) {
                frame->x[0] = 0;
                frame->x[1] = bootInfo.reservedMemorySize;
            } else if (item == logSizeConfigItem) {
                frame->x[0] = 0;
                frame->x[1] = DebugLogGetWrittenSize();
            } else if (item == HotSwap::HotSwapConfigItem) {
                frame->x[0] = 0;
                frame->x[1] = (HotSwap::IsAlternateImageAvailable() ? 1 : 0) | (HotSwap::IsAlternateInstanceRunning() ? 2 : 0);
#if THERMOSPHERE_SD_SELFTEST
            } else if (item == sdLiveTestConfigItem) {
                frame->x[0] = 0;
                frame->x[1] = platform::SdCard::RunLiveTest();
            } else if (item == sdLiveWriteTestConfigItem) {
                frame->x[0] = 0;
                frame->x[1] = platform::SdCard::RunLiveWriteTest();
            } else if (item == ramSaveTestConfigItem || item == ramSaveAllTestConfigItem) {
                frame->x[0] = 0;
                frame->x[1] = platform::SdCard::RunRamSaveTest(item == ramSaveTestConfigItem ? 256ul << 20 : ~0ul);
            } else if (item >= sleepEntryTestStageConfigItem && item <= sleepEntryTestStageConfigItem + platform::SdCard::SleepEntryTestStage_RoundTripAll) {
                frame->x[0] = 0;
                frame->x[1] = platform::SdCard::SetSleepEntryTestStage(static_cast<u32>(item - sleepEntryTestStageConfigItem));
            } else if (item == alternateBootConfigItem) {
                frame->x[0] = 0;
                frame->x[1] = HotSwap::ArmSwap() ? 1 : 0;
            } else if (item == watchdogTestConfigItem) {
                DEBUG("EL2: watchdog test: the console resets in 10s\n");
                platform::SetWatchdog(10);
                frame->x[0] = 0;
                frame->x[1] = 0;
            } else if (item == alternateUpConfigItem) {
                HotSwap::DisarmAlternateBootWatchdog();
                frame->x[0] = 0;
                frame->x[1] = 0;
            } else if (item == dumpAlternateLogConfigItem || item == dumpColdbootLogConfigItem) {
                frame->x[0] = 0;
                frame->x[1] = platform::SdCard::DumpSavedLog(item == dumpColdbootLogConfigItem);
#if defined(PLATFORM_TEGRA_T210_NINTENDO)
            } else if (item == statusScreenTestConfigItem) {
                platform::StatusScreenNote("Status screen test");
                platform::StatusScreenNote("Off again in 5s");
                util::WaitMicroSeconds(5'000'000);
                platform::StatusScreenOff();
                frame->x[0] = 0;
                frame->x[1] = 0;
#endif
            } else if (item == ramContentProbeConfigItem) {
                frame->x[0] = 0;
                frame->x[1] = platform::SdCard::RunRamContentProbe();
            } else if (item >= selfSwapConfigItem && item <= selfSwapConfigItem + 3) {
                frame->x[0] = 0;
                frame->x[1] = HotSwap::ArmSelfSwap(static_cast<HotSwap::SelfSwapMode>(HotSwap::SelfSwap_Resume + (item - selfSwapConfigItem))) ? 1 : 0;
#endif
            } else if (item >= logChunkConfigItems && item < 2 * logChunkConfigItems) {
                const auto chunk = DebugLogReadChunk(item - logChunkConfigItems);
                frame->x[0] = chunk.has_value() ? 0 : invalidArgumentResult;
                frame->x[1] = chunk.value_or(0);
            } else {
                handled = false;
            }

            if (handled) {
                frame->SkipInstruction(4);
                return;
            }
        }
#endif

        // Hooks go here
        switch (funcId) {
            case 0xC4000001: {
                // CPU_SUSPEND
                // Power level 2 (the system's): deep sleep, all of Horizon's devices put to sleep, this core the last one
                if (((frame->ReadRegister(1) >> 24) & 3) == 2) {
#if THERMOSPHERE_SD_SELFTEST == 1
                    platform::SdCard::RunSleepEntryTest();
#endif
                    HotSwap::OnSystemSuspend(frame);
                }
                CpuSuspendHook(frame, 2);
                break;
            }
            case 0xC400000C:
            case 0xC400000E: {
                // CPU_DEFAULT_SUSPEND
                // SYSTEM_SUSPEND
                // (neither is implemented in NN's secure monitor...)
                CpuSuspendHook(frame, 1);
                break;
            }
            case 0x84000002: {
                // CPU_OFF
                CpuOffHook();
                break;
            }
            case 0xC4000003: {
                // CPU_ON
                CpuOnHook(frame);
                break;
            }
            case 0x84000008:
            case 0x84000009:
                // SYSTEM_OFF, not implemented by Nintendo & we dont't support it in our debugger model (yet?)
                // SYSTEM_RESET, same
                break;

            default:
                // Other unimportant functions we don't care about
                break;
        }

#if THERMOSPHERE_SCREEN_LOG
        // ReadWriteRegister
        if (smcId == 1 && funcId == 0xC3000008 && HandleDisplayAsidAccess(frame)) {
            frame->SkipInstruction(4);
            return;
        }
#endif

#if THERMOSPHERE_SCREEN_LOG
        // Trace the calls the kernel makes while booting, all those which have to do with power,
        // and the ones it only makes when it panics: ShowError, or asking for the address of the
        // payload to reboot to (configuration item 65008) when there is an exception to report.
        static std::atomic<u32> numTracedCalls{};
        const bool isPowerCall = (funcId & 0xBFFFFF00) == 0x84000000;
        const bool isKernelPanic = smcId == 1 && (funcId == 0xC3000006 || (funcId == 0xC3000004 && frame->x[1] == 65008));
        const bool traced = isPowerCall || isKernelPanic || numTracedCalls.fetch_add(1) < 160;
        if (isKernelPanic) {
            // Exosphere would reboot the console, and what we know along with it. Show where the kernel
            // was instead (its vectors tell where it is loaded, its stack holds the return addresses)
            // and stop here.
            // Has to fit on the screen: key registers, then the call chain (frame pointers) and the kernel's base
            DEBUG("\nKERNEL PANIC core %u, smc %08x(%lx)\n", currentCoreCtx->GetCoreId(), funcId, frame->x[1]);
            DEBUG(
                "esr %08lx far %lx elr %lx\n",
                THERMOSPHERE_GET_SYSREG(esr_el1), THERMOSPHERE_GET_SYSREG(far_el1), THERMOSPHERE_GET_SYSREG(elr_el1)
            );
            DEBUG("vbar %lx sp %lx\ncalls:", THERMOSPHERE_GET_SYSREG(vbar_el1), frame->sp_el1);
            u64 fp = frame->x[29];
            for (u32 i = 0; i < 16 && fp != 0 && (fp & 0xF) == 0; i++) {
                u64 record[2] = {};
                if (GuestReadMemory(fp, sizeof(record), record) != sizeof(record)) {
                    break;
                }
                DEBUG("%s%lx", (i % 4) == 0 ? "\n" : " ", record[1]);
                fp = record[0];
            }
            DEBUG("\n");
            for (;;) {
                cpu::wfi();
            }
        }

        if (traced) {
            DEBUG("%u:smc%u %08x %lx %lx", currentCoreCtx->GetCoreId(), smcId, funcId, frame->x[1], frame->x[2]);
        }
        CallSmcIndirect(frame, smcId);
        if (traced) {
            DEBUG(" > %lx %lx\n", frame->x[0], frame->x[1]);
        }
#else
        // Hot swap development aid: which call a core is in, should the secure monitor never come back from it
        HotSwap::NoteSmcForwarded(frame, smcId, funcId);
        CallSmcIndirect(frame, smcId);
        HotSwap::NoteSmcReturned();
#endif
        frame->SkipInstruction(4);
    }

}
