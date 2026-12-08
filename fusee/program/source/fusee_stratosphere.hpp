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
#include <vapours.hpp>
#pragma once

namespace ams::nxboot {

    /* allow_fs_replacement: whether a KIP in sdmc:/atmosphere/kips may replace FS. */
    u32 ConfigureStratosphere(const u8 *nn_package2, ams::TargetFirmware target_firmware, bool emummc_enabled, bool nogc_enabled, bool allow_fs_replacement);

    /* Forgets what ConfigureStratosphere decided, so that it can be run again (for the other Horizon instance). */
    void ResetStratosphereConfiguration();

    /* Writes the kernel payload (mesosphere then the INI1, as configured) at payload_data; returns its size. */
    u32 ComposeKernelPayload(u8 *payload_data, ams::TargetFirmware target_firmware, bool emummc_enabled);

    void RebuildPackage2(ams::TargetFirmware target_firmware, bool emummc_enabled, bool hypervisor_enabled);

    /* The memory to be set aside for the hypervisor and its other guests (none: size 0), and how much of it, from */
    /* its start, no device may reach (the rest is the hypervisor's DMA window). */
    void GetHypervisorMemoryReservation(u64 *out_address, u64 *out_size, u64 *out_protected_size);

    /* Sets aside room for the other Horizon instance too (hot swap). Before anything asks for the reservation. */
    void EnableHotSwapArea();
    u64 GetHotSwapAreaSize();

    /* Tells the hypervisor (in the package2 RebuildPackage2 built) where the other instance's image is. */
    void SetHotSwapImageAddress(u64 address);

    /* Hands our boot's timeline (fusee_boot_profile.hpp) to the hypervisor in that package2, if there's one. */
    void SetHypervisorLoaderMarks(const u32 *marks, size_t count);

}