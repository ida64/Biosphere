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
#pragma once
#include <exosphere.hpp>

namespace ams::nxboot {

    /* Where our boot spends its time: the SoC's microsecond counter (TIMERUS, from its reset) at each step, handed */
    /* to the hypervisor (SetHypervisorLoaderMarks), which puts them in its boot profile by index. The host's boot */
    /* benchmark (sw2-forward work/thermo/bootbench.py, LOADER_STEPS) names them: keep the order in sync. */
    enum BootStep {
        BootStep_Main,
        BootStep_SecureInitialized,
        BootStep_SdramInitialized,
        BootStep_SdCardInitialized,
        BootStep_SdCardMounted,
        BootStep_PackageOpened,
        BootStep_MemoryTrained,
        BootStep_PackageRead,
        BootStep_DisplayShown,
        BootStep_KeysDerived,
        BootStep_StorageReady,
        BootStep_PackagesLoaded,
        BootStep_WarmbootLoaded,
        BootStep_HotSwapImageBuilt,
        BootStep_StratosphereConfigured,
        BootStep_ExosphereConfigured,
        BootStep_Package2Rebuilt,
        BootStep_SecureMonitorReady,
        BootStep_Finalized,

        BootStep_Count,
    };

    void MarkBootStep(BootStep step);
    const u32 *GetBootStepMarks();

}
