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

#include "defines.hpp"

#include "hvisor_boot_profile.hpp"
#include "hvisor_core_context.hpp"
#include "hvisor_debug_manager.hpp"
#include "hvisor_exception_dispatcher.hpp"
#include "hvisor_exception_stack_frame.hpp"
#include "hvisor_fpu_register_cache.hpp"
#include "hvisor_generic_timer.hpp"
#include "hvisor_guest.hpp"
#include "hvisor_guest_image.hpp"
#include "hvisor_hot_swap.hpp"
#include "hvisor_hw_breakpoint_manager.hpp"
#include "hvisor_irq_manager.hpp"
#include "hvisor_memory_map.hpp"
#include "hvisor_scheduler.hpp"
#include "hvisor_stage2.hpp"
#include "hvisor_sw_breakpoint_manager.hpp"
#include "hvisor_transport_interface.hpp"
#include "hvisor_watchpoint_manager.hpp"

#include "cpu/hvisor_cpu_instructions.hpp"
#include "cpu/hvisor_cpu_sysreg_general.hpp"
#include "platform/hvisor_platform.hpp"

#if defined(PLATFORM_QEMU)
#include "util_semihosting.hpp"
#endif

#if THERMOSPHERE_SD_SELFTEST
#include "platform/tegra/hvisor_sd_card.hpp"
#endif

#if THERMOSPHERE_SCREEN_LOG
#include "platform/tegra/hvisor_platform_tegra_screen_log.hpp"
// Where boot is at, in a way that doesn't depend on anything working but the framebuffer
#define BOOT_STEP(step) ::ams::hvisor::platform::ScreenLogShowValue(11, "boot step", step)
#else
#define BOOT_STEP(step) static_cast<void>(0)
#endif

// BSS includes real bss and tmp bss
extern "C" u8 __bss_start__[], __real_bss_end__[], __bss_end__[];

namespace ams::hvisor {

    namespace {

        void InitializeSystemRegisters()
        {
            // Set system to sane defaults, aarch64 for el1, mmu&caches initially disabled for EL1, etc.
            THERMOSPHERE_SET_SYSREG(hcr_el2,        0x80000000ul);
            THERMOSPHERE_SET_SYSREG(dacr32_el2,     0xFFFFFFFFul);  // unused
            THERMOSPHERE_SET_SYSREG(sctlr_el1,      0x00C50838ul);

            // What we get these with depends on who ran before us: the guest gets the real identity of the core
            // it runs on, FP/SIMD and trace registers are not trapped, neither is anything AArch32.
            THERMOSPHERE_SET_SYSREG(vpidr_el2,      THERMOSPHERE_GET_SYSREG(midr_el1));
            THERMOSPHERE_SET_SYSREG(vmpidr_el2,     THERMOSPHERE_GET_SYSREG(mpidr_el1));
            THERMOSPHERE_SET_SYSREG(cptr_el2,       0x000033FFul);
            THERMOSPHERE_SET_SYSREG(hstr_el2,       0x00000000ul);

            THERMOSPHERE_SET_SYSREG(mdcr_el2,       0x00000000ul);
            THERMOSPHERE_SET_SYSREG(mdscr_el1,      0x00000000ul);

            // Timer stuff
            THERMOSPHERE_SET_SYSREG(cntvoff_el2,    0x00000000ul);
            THERMOSPHERE_SET_SYSREG(cnthctl_el2,    0x00000003ul);  // Don't trap anything for now; event streams disabled
            THERMOSPHERE_SET_SYSREG(cntkctl_el1,    0x00000003ul);  // Don't trap anything for now; event streams disabled
            THERMOSPHERE_SET_SYSREG(cntp_ctl_el0,   0x00000000ul);
            THERMOSPHERE_SET_SYSREG(cntv_ctl_el0,   0x00000000ul);

            cpu::dsb();
            cpu::isb();
        }

#if defined(PLATFORM_QEMU)
        // Note: !! hardcoded addresses !!
        constexpr uintptr_t RamBase = 0x40000000ul;
        constexpr uintptr_t PrimaryGuestLoadAddress = RamBase + 0x20100000ul;
        constexpr size_t MaxKernelSize = 1ul << 20;
        // Where secondary guest images go before being put in place: the primary test kernel doesn't use this
        constexpr uintptr_t GuestImageStagingAddress = RamBase + 0x10000000ul;
        constexpr size_t MaxGuestImageSize = 64ul << 20;

        ssize_t DownloadViaSemihosting(uintptr_t loadAddress, const char *name, size_t maxSize)
        {
            DEBUG("Loading %s via semihosted file I/O at 0x%lx... ", name, loadAddress);
            ssize_t ret = util::SemihostingFile::DownloadFile(reinterpret_cast<void *>(loadAddress), name, maxSize);
            DEBUG(ret > 0 ? "OK!\n" : "failed (%ld)\n", static_cast<long>(ret));
            return ret;
        }

        void LoadKernelsViaSemihosting()
        {
            // All of the RAM is in there
            MemoryMap::MapIdentityBlock(RamBase);

            ENSURE(DownloadViaSemihosting(PrimaryGuestLoadAddress, "test_kernel.bin", MaxKernelSize) > 0);
            currentCoreCtx->SetKernelEntrypoint(PrimaryGuestLoadAddress);

            // Secondary guest N runs guestN.bin (see hvisor_guest_image.hpp), or the same kernel as the primary one
            for (u32 id = 1; id < Guest::GetCount(); id++) {
                char name[16];
                sprintf(name, "guest%u.bin", id);
                ssize_t size = DownloadViaSemihosting(GuestImageStagingAddress, name, MaxGuestImageSize);
                if (size <= 0) {
                    size = DownloadViaSemihosting(GuestImageStagingAddress, "test_kernel.bin", MaxKernelSize);
                }
                ENSURE(size > 0);

                Guest &guest = Guest::Get(id);
                const GuestConfig &config = guest.GetConfig();
                const auto params = LoadGuestImage(
                    reinterpret_cast<const u8 *>(GuestImageStagingAddress), size, config.ramIpa, config.ramPa, config.ramSize
                );
                guest.SetBootParameters(params.entrypoint, params.argument);
            }

            MemoryMap::UnmapIdentityBlock(RamBase);
        }
#endif

        void StartSecondaryGuests()
        {
            // Their first virtual CPU is the one pinned to this core, the boot core
            for (u32 id = 1; id < Guest::GetCount(); id++) {
                Guest &guest = Guest::Get(id);
                const GuestConfig &config = guest.GetConfig();
                DEBUG("EL2: starting guest %u at 0x%lx\n", id, config.entrypoint);
                guest.PowerOnVCpu(currentCoreCtx->GetCoreId(), config.entrypoint, config.argument, 0);
            }
        }

    }

    void InitializeSystem(u32 coreId, bool isBootCore, u64 argument)
    {
        BOOT_STEP(6);
        CoreContext::InitializeCoreInstance(coreId, isBootCore, argument);
        BOOT_STEP(7);
        InitializeSystemRegisters();
        BOOT_STEP(8);

        if (isBootCore) {
            if (CoreContext::IsColdboot()) {
                std::memset(__bss_start__, 0, __real_bss_end__ - __bss_start__);
            }
            BOOT_STEP(9);

            std::memset(__real_bss_end__, 0, __bss_end__ - __real_bss_end__);
            BOOT_STEP(10);
        }

        if (isBootCore) {
            DEBUG(
                "EL2: thermosphere started on core %u (%s), running from 0x%lx\n",
                coreId, CoreContext::IsColdboot() ? "coldboot" : "warmboot", MemoryMap::GetStartPa()
            );
        }

        if (isBootCore) {
            // Needs to be done before anything uses the guests, and that starts with their address spaces
            Guest::InitializeAll();
        }

        EnableStage2();
        if (isBootCore) {
            DEBUG("EL2: stage 2 enabled\n");
        }

        if (isBootCore) {
            MemoryMap::ResetPlatformMmio();
            platform::MapDevices();

            // Don't broadcast, since it's only ran once per boot by only one core, before the others are started...
            cpu::TlbInvalidateEl2Local();
            cpu::dsb();
            cpu::isb();
        }
    }

    void Main(ExceptionStackFrame *frame, u64 pct)
    {
        const bool isBootCore = currentCoreCtx->IsBootCore();
        if (isBootCore && CoreContext::IsColdboot()) {
            BootProfile::Start(pct);
        }

        // The frame we're given is the one the guest will be entered with (see start.s);
        // debug events reported below refer to it.
        currentCoreCtx->SetGuestFrame(frame);

        // From here on, this core is running the primary guest's virtual CPU (which is yet to start)
        Scheduler::InitializeForCurrentCore(frame);

        IrqManager::GetInstance().Initialize();

        // Device initialization may need to wait
        GenericTimer::GetInstance().Initialize();
        if (isBootCore) {
            DEBUG("EL2: interrupts and timer initialized\n");
        }

        if (isBootCore) {
            TransportInterface::InitializeLayer();
            DebugLogInitialize();
        }

        DebugManager::GetInstance().Initialize(TransportInterface::Type::Uart, platform::DefaultUartId, platform::DefaultUartFlags);

        if (isBootCore) {
            DEBUG("EL2: core %u reached main first!\n", currentCoreCtx->GetCoreId());
        }

        EnableGeneralTraps();

        HwBreakpointManager::GetInstance().Initialize();
        WatchpointManager::GetInstance().Initialize();
        SwBreakpointManager::GetInstance().Initialize();

        if (isBootCore) {
            if (currentCoreCtx->GetKernelEntrypoint() == 0) {
#if defined(PLATFORM_QEMU)
                LoadKernelsViaSemihosting();
#else
                PANIC("Kernel not loaded!\n");
#endif
            }

            // The other Horizon instance's image (hot swap) lies in the primary guest's RAM: take it before that runs
            if (CoreContext::IsColdboot()) {
                BootProfile::Mark("hypervisor initialized");
                HotSwap::LoadAlternateImage();
                BootProfile::Mark("hot swap image loaded");
#if defined(PLATFORM_TEGRA_T210_NINTENDO)
                // The pins as the boot chain left them, for the other instance to start with (see HotSwap)
                platform::SaveColdbootPinState();
#endif
            }
#if THERMOSPHERE_SD_SELFTEST == 1
            // Only this core runs, the primary guest hasn't started or resumed yet
            if (CoreContext::IsColdboot()) {
                platform::SdCard::CaptureColdbootState();
                BootProfile::Mark("coldboot PMIC state captured");
#if THERMOSPHERE_BOOT_WATCH
                HotSwap::WatchColdboot();
#endif
            } else {
                platform::SdCard::MarkLogSaveStart();
                platform::SdCard::LogHardwareState("wake");
            }
#elif THERMOSPHERE_SD_SELFTEST == 2
            platform::SdCard::LogHardwareState(CoreContext::IsColdboot() ? "coldboot" : "wake");
#endif

            // Hot swap (see HotSwap::OnWake): the other instance, where its own deep sleep resumes or, the first time,
            // as on coldboot
            if (!CoreContext::IsColdboot()) {
                if (const auto entry = HotSwap::OnWake(); entry.has_value()) {
                    currentCoreCtx->SetKernelEntrypoint(entry->first);
                    currentCoreCtx->SetKernelArgument(entry->second);
                }
            }
        } else {
            DEBUG("EL2: core %u reached main!\n", currentCoreCtx->GetCoreId());
        }

        CoreContext::SetCurrentCoreActive();

        // Set up exception frame: init regs to 0, set spsr, elr, etc.
        *frame = {};
        frame->spsr_el2     = (0xF << 6) | (1 << 2) | 1; // EL1h+DAIF
        frame->elr_el2      = currentCoreCtx->GetKernelEntrypoint();
        frame->x[0]         = currentCoreCtx->GetKernelArgument();
        frame->cntpct_el0   = pct;

        // Initialize FPU registers -- no need to memset, the regcache is in .tempbss
        auto &fpuRegisterCache = FpuRegisterCache::GetInstance();
        fpuRegisterCache.TakeOwnership();
        fpuRegisterCache.CommitRegisters();
        fpuRegisterCache.CleanInvalidate();

        if (isBootCore) {
            if (CoreContext::IsColdboot() && platform::AreSecondaryGuestsPresent()) {
                platform::LoadSecondaryGuests();
                StartSecondaryGuests();
                BootProfile::Mark("secondary guests started", Guest::GetCount() - 1);
            } else if (!CoreContext::IsColdboot() && platform::AreSecondaryGuestsPresent()) {
                // Their state survived (see Guest::instances): they carry on, each vCPU once its core is back
                DEBUG("EL2: waking up, the secondary guests resume\n");
            } else if (Guest::GetCount() > 1) {
                DEBUG("EL2: the boot chain didn't set memory aside for the secondary guests, not starting them\n");
            }
        }

        // Without a debugger attached, the only event that still stops us is the break on boot
        const bool breakOnBoot = isBootCore && THERMOSPHERE_BREAK_ON_BOOT != 0;
        DEBUG(
            "EL2: core %u entering the kernel at 0x%lx, x0 = 0x%lx\n",
            currentCoreCtx->GetCoreId(), currentCoreCtx->GetKernelEntrypoint(), currentCoreCtx->GetKernelArgument()
        );
        BootProfile::MarkKernelEntry(currentCoreCtx->GetCoreId(), currentCoreCtx->GetKernelEntrypoint());
        DebugManager::GetInstance().ReportEvent(breakOnBoot ? DebugEventInfo::DebuggerBreak : DebugEventInfo::CoreOn);
    }

}
