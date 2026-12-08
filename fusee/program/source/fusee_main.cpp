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
#include <exosphere.hpp>
#include "fusee_display.hpp"
#include "sein/fusee_secure_initialize.hpp"
#include "sdram/fusee_sdram.hpp"
#include "mtc/fusee_mtc.hpp"
#include "fs/fusee_fs_api.hpp"
#include "fusee_overlay_manager.hpp"
#include "fusee_sd_card.hpp"
#include "fusee_fatal.hpp"
#include "fusee_external_package.hpp"
#include "fusee_setup_horizon.hpp"
#include "fusee_secmon_sync.hpp"
#include "fusee_stratosphere.hpp"
#include "fusee_boot_profile.hpp"

namespace ams::nxboot {

    namespace {

        /* The hypervisor build of Atmosphère lives in atmosphere/thermosphere/, next to a stock install it leaves */
        /* alone: package3, stratosphere.romfs, reboot_payload.bin, thermosphere.bin, exosphere.ini overrides. */
        constexpr const char ExternalPackageFilePath[] = "sdmc:/atmosphere/thermosphere/package3";
        constexpr const char StratosphereRomfsFilePath[] = "sdmc:/atmosphere/thermosphere/stratosphere.romfs";

        /* package3 and stratosphere.romfs can't be replaced while Horizon runs (ams.mitm holds them open). Their */
        /* next version can be put next to them, as "<name>.next": we put it in place here, before anything opens */
        /* them. The old one is kept as "<name>.prev". Interrupted half-way, it ends on the next boot. */
        void ApplyStagedUpdate(const char *path) {
            char next[0x80], prev[0x80];
            util::SNPrintf(next, sizeof(next), "%s.next", path);
            util::SNPrintf(prev, sizeof(prev), "%s.prev", path);

            fs::DirectoryEntryType type;
            bool archive;
            if (R_FAILED(fs::GetEntryType(std::addressof(type), std::addressof(archive), next))) {
                return;
            }

            static_cast<void>(fs::DeleteFile(prev));
            if (R_SUCCEEDED(fs::GetEntryType(std::addressof(type), std::addressof(archive), path))) {
                if (const Result result = fs::RenameFile(path, prev); R_FAILED(result)) {
                    ShowFatalError("Failed to move %s aside: 0x%08" PRIx32 "!\n", path, result.GetValue());
                }
            }
            if (const Result result = fs::RenameFile(next, path); R_FAILED(result)) {
                ShowFatalError("Failed to put %s in place: 0x%08" PRIx32 "!\n", next, result.GetValue());
            }
        }

        constinit fs::FileHandle g_package_file;

        void OpenExternalPackage() {
            Result result;

            /* Take in any update of it, and of stratosphere.romfs (which goes with it). */
            ApplyStagedUpdate(ExternalPackageFilePath);
            ApplyStagedUpdate(StratosphereRomfsFilePath);

            /* Open external package. */
            if (R_FAILED((result = fs::OpenFile(std::addressof(g_package_file), ExternalPackageFilePath, fs::OpenMode_Read)))) {
                ShowFatalError("Failed to open %s!\n", ExternalPackageFilePath);
            }

            /* Get file size. */
            s64 file_size;
            if (R_FAILED((result = fs::GetFileSize(std::addressof(file_size), g_package_file)))) {
                ShowFatalError("Failed to get package3 size: 0x%08" PRIx32 "\n", result.GetValue());
            }

            /* Check file size. */
            if (static_cast<size_t>(file_size) != ExternalPackageSize) {
                ShowFatalError("package3 seems corrupted (size 0x%zx != 0x%zx)", static_cast<size_t>(file_size), ExternalPackageSize);
            }
        }

        void ReadFullExternalPackage() {
            Result result;

            if (R_FAILED((result = fs::ReadFile(g_package_file, 0, const_cast<void *>(static_cast<const void *>(std::addressof(GetExternalPackage()))), ExternalPackageSize)))) {
                ShowFatalError("Failed to read %s!\n", ExternalPackageFilePath);
            }
        }

        void CloseExternalPackage() {
            fs::CloseFile(g_package_file);
        }

    }

    void Main() {
        MarkBootStep(BootStep_Main);

        /* Perform secure hardware initialization. */
        SecureInitialize(true);
        MarkBootStep(BootStep_SecureInitialized);

        /* Overclock the bpmp. */
        clkrst::SetBpmpClockRate(fuse::GetSocType() == fuse::SocType_Mariko ? clkrst::BpmpClockRate_589MHz : clkrst::BpmpClockRate_576MHz);

        /* Initialize Sdram. */
        InitializeSdram();
        MarkBootStep(BootStep_SdramInitialized);

        /* Initialize cache. */
        hw::InitializeDataCache();

        /* Initialize SD card. */
        {
            Result result = InitializeSdCard();
            if (R_FAILED(result)) {
                ShowFatalError("Failed to initialize the SD card: 0x%08" PRIx32 "\n", result.GetValue());
            }
        }
        MarkBootStep(BootStep_SdCardInitialized);

        /* Mount SD card. */
        if (!fs::MountSdCard()) {
            ShowFatalError("Failed to mount the SD card.");
        }
        MarkBootStep(BootStep_SdCardMounted);

        /* If we have a fatal error, save and display it. */
        SaveAndShowFatalError();

        /* Open the external package. */
        OpenExternalPackage();
        MarkBootStep(BootStep_PackageOpened);

        /* Load the memory training overlay. */
        LoadOverlay(g_package_file, OverlayId_MemoryTraining);

        /* Do memory training. */
        DoMemoryTraining();
        MarkBootStep(BootStep_MemoryTrained);

        /* Read the rest of the archive file. */
        ReadFullExternalPackage();
        MarkBootStep(BootStep_PackageRead);

        /* Save the memory training overlay. */
        SaveMemoryTrainingOverlay();

        /* No splash screen: Horizon brings the display up itself, and the panel's power-up and power-down sequences */
        /* cost us over half a second (the hypervisor's screen log, which needs it on, brings it up below). */
        MarkBootStep(BootStep_DisplayShown);

        /* Close the external package. */
        CloseExternalPackage();

        /* Perform rest of the boot process. */
        SetupAndStartHorizon();

        /* Restore the memory training overlay. */
        RestoreMemoryTrainingOverlay();

        /* Restore memory clock rate. */
        RestoreMemoryClockRate();

        /* Restore secure monitor code. */
        RestoreSecureMonitorOverlay();

        /* The hypervisor's screen log draws in our framebuffer, on a display left on for it. */
        if (ShouldKeepDisplayOn()) {
            InitializeDisplay();
            ShowDisplay();
        }

        /* Finalize sd card. */
        FinalizeSdCard();

        /* Hand our timeline to the hypervisor, while it is still in package2 (exosphere loads that once we're done) */
        MarkBootStep(BootStep_Finalized);
        SetHypervisorLoaderMarks(GetBootStepMarks(), BootStep_Count);

        /* Finalize the data cache. */
        hw::FinalizeDataCache();

        /* Downclock the bpmp. */
        clkrst::SetBpmpClockRate(clkrst::BpmpClockRate_408MHz);

        /* Signal to the secure monitor that we're done. */
        SetBootloaderState(pkg1::BootloaderState_Done);

        /* Halt ourselves. */
        while (true) {
            reg::Write(secmon::MemoryRegionPhysicalDeviceFlowController.GetAddress() + FLOW_CTLR_HALT_COP_EVENTS, FLOW_REG_BITS_ENUM(HALT_COP_EVENTS_MODE, FLOW_MODE_STOP),
                                                                                                                  FLOW_REG_BITS_ENUM(HALT_COP_EVENTS_JTAG,        ENABLED));
        }
    }

}
