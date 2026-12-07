/*
 * Copyright (c) 2019 m4xw <m4x@m4xw.net>
 * Copyright (c) 2019 Atmosphere-NX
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

#ifndef __FS_OFFSETS_H__
#define __FS_OFFSETS_H__

#include <stddef.h>
#include <stdint.h>
#include "FS_versions.h"

typedef struct {
    int opcode_reg;
    uint32_t adrp_offset;
    uint32_t add_rel_offset;
} fs_offsets_nintendo_path_t;

typedef struct {
    // Accessor vtable getters
    uintptr_t sdmmc_accessor_gc;
    uintptr_t sdmmc_accessor_sd;
    uintptr_t sdmmc_accessor_nand;
    // Hooks
    uintptr_t sdmmc_wrapper_read;
    uintptr_t sdmmc_wrapper_write;
    uintptr_t rtld;
    uintptr_t rtld_destination;
    uintptr_t clkrst_set_min_v_clock_rate;
    // Misc funcs
    uintptr_t lock_mutex;
    uintptr_t unlock_mutex;
    uintptr_t sdmmc_accessor_controller_open;
    uintptr_t sdmmc_accessor_controller_close;
    // Misc data
    uintptr_t sd_mutex;
    uintptr_t nand_mutex;
    uintptr_t active_partition;
    uintptr_t sdmmc_das_handle;
    // NOPs
    uintptr_t sd_das_init;
    // Nintendo Paths
    fs_offsets_nintendo_path_t nintendo_paths[];
} fs_offsets_t;

const fs_offsets_t *get_fs_offsets(enum FS_VER version);

// What the hot swap hooks (hotswap/hotswap.c) patch and use in FS. Addresses are image-relative.
typedef struct {
    // PSC handler: BL to the device sleep (after FS synced the SD FAT volumes) and to the device awaken
    uintptr_t sleep_call;
    uintptr_t sleep_target;
    uintptr_t wake_call;
    uintptr_t wake_target;
    // nnSdk primitives
    uintptr_t sdk_mutex_lock;
    uintptr_t sdk_mutex_unlock;
    uintptr_t rw_lock_write_acquire;
    uintptr_t rw_lock_write_release;
    uintptr_t semaphore_acquire;
    uintptr_t semaphore_release;
    uintptr_t weak_ptr_lock;
    uintptr_t weak_ptr_release_weak;
    uintptr_t thread_context;
    // FS: core object (+0x10 SD creator, +0x20 mounted SD FAT list), DetachSdCard, FatFileSystem cache discard
    uintptr_t fs_core;
    uintptr_t sd_detach;
    uintptr_t fat_discard_caches;
    // Vtables (what an object's first word points to): the SD card's FatFileSystem (a subclass of it, its own
    // fields past FatFileSystem's), and the wrapper the mounted SD FAT list holds it in (its lock at +0x18, the
    // FatFileSystem at +0x8)
    uintptr_t fat_vtable;
    uintptr_t fat_wrapper_vtable;
    // PrFILE2 (FAT library)
    uintptr_t pf_semaphore;
    uintptr_t pf_context_enter;
    uintptr_t pf_context_leave;
    uintptr_t pf_volume_lock;
    uintptr_t pf_volume_unlock;
    uintptr_t pf_volumes;
    uint32_t pf_volume_size;
    uint32_t pf_vol_flags;
    uint32_t pf_vol_lock;
    uint32_t pf_vol_fat_ring;
    uint32_t pf_vol_data_ring;
    uint32_t pf_vol_sfd_count;
    uint32_t pf_vol_sfd_array;
    uint32_t pf_sfd_size;
    // SD card manager (port 1) and the sdmmc SD port
    uintptr_t sd_port_lock;
    uintptr_t sd_manager_initialized;
    uintptr_t sd_manager;
    uintptr_t sdmmc_sd_activate;
    uintptr_t sdmmc_sd_deactivate;
    uintptr_t sdmmc_sd_get_cid;
} fs_hotswap_offsets_t;

// NULL when hot swap doesn't support this FS version
const fs_hotswap_offsets_t *get_fs_hotswap_offsets(enum FS_VER version);

#endif // __FS_OFFSETS_H__
