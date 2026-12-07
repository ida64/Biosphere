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
#ifndef __FS_2350_EXFAT_H__
#define __FS_2350_EXFAT_H__

// Accessor vtable getters
#define FS_OFFSET_2350_EXFAT_SDMMC_ACCESSOR_GC   0x1BE850
#define FS_OFFSET_2350_EXFAT_SDMMC_ACCESSOR_SD   0x1C0850
#define FS_OFFSET_2350_EXFAT_SDMMC_ACCESSOR_NAND 0x1BEE80

// Hooks
#define FS_OFFSET_2350_EXFAT_SDMMC_WRAPPER_READ  0x1BA780
#define FS_OFFSET_2350_EXFAT_SDMMC_WRAPPER_WRITE 0x1BA7E0
#define FS_OFFSET_2350_EXFAT_RTLD                0x2F530
#define FS_OFFSET_2350_EXFAT_RTLD_DESTINATION    ((uintptr_t)(INT64_C(-0x4C)))

#define FS_OFFSET_2350_EXFAT_CLKRST_SET_MIN_V_CLK_RATE 0x1DD9F0

// Misc funcs
#define FS_OFFSET_2350_EXFAT_LOCK_MUTEX          0x1B32A0
#define FS_OFFSET_2350_EXFAT_UNLOCK_MUTEX        0x1B32F0

#define FS_OFFSET_2350_EXFAT_SDMMC_WRAPPER_CONTROLLER_OPEN  0x1BA740
#define FS_OFFSET_2350_EXFAT_SDMMC_WRAPPER_CONTROLLER_CLOSE 0x1BA760

// Misc Data
#define FS_OFFSET_2350_EXFAT_SD_MUTEX            0x1006408
#define FS_OFFSET_2350_EXFAT_NAND_MUTEX          0x1001D70
#define FS_OFFSET_2350_EXFAT_ACTIVE_PARTITION    0x1001DB0
#define FS_OFFSET_2350_EXFAT_SDMMC_DAS_HANDLE    0xFDFBE8

// NOPs
#define FS_OFFSET_2350_EXFAT_SD_DAS_INIT         0x2CAA8

// Hot swap (see hotswap/hotswap.c): PSC handler call sites and what the hooks use
#define FS_OFFSET_2350_EXFAT_HOTSWAP_SLEEP_CALL               0x2D8B8
#define FS_OFFSET_2350_EXFAT_HOTSWAP_SLEEP_TARGET             0x2CEA0
#define FS_OFFSET_2350_EXFAT_HOTSWAP_WAKE_CALL                0x2D870
#define FS_OFFSET_2350_EXFAT_HOTSWAP_WAKE_TARGET              0x2CE20
#define FS_OFFSET_2350_EXFAT_HOTSWAP_SDK_MUTEX_LOCK           0x1B3550
#define FS_OFFSET_2350_EXFAT_HOTSWAP_SDK_MUTEX_UNLOCK         0x1B3570
#define FS_OFFSET_2350_EXFAT_HOTSWAP_RW_LOCK_WRITE_ACQUIRE    0x1B3410
#define FS_OFFSET_2350_EXFAT_HOTSWAP_RW_LOCK_WRITE_RELEASE    0x1B3420
#define FS_OFFSET_2350_EXFAT_HOTSWAP_SEMAPHORE_ACQUIRE        0x1B3670
#define FS_OFFSET_2350_EXFAT_HOTSWAP_SEMAPHORE_RELEASE        0x1B3710
#define FS_OFFSET_2350_EXFAT_HOTSWAP_WEAK_PTR_LOCK            0x1E6CC0
#define FS_OFFSET_2350_EXFAT_HOTSWAP_WEAK_PTR_RELEASE_WEAK    0x1E6C80
#define FS_OFFSET_2350_EXFAT_HOTSWAP_THREAD_CONTEXT           0x17DD10
#define FS_OFFSET_2350_EXFAT_HOTSWAP_FS_CORE                  0xFDD438
#define FS_OFFSET_2350_EXFAT_HOTSWAP_SD_DETACH                0xDA350
#define FS_OFFSET_2350_EXFAT_HOTSWAP_FAT_DISCARD_CACHES       0xE3040
#define FS_OFFSET_2350_EXFAT_HOTSWAP_FAT_VTABLE               0x258348
#define FS_OFFSET_2350_EXFAT_HOTSWAP_FAT_WRAPPER_VTABLE       0x25F6A8
#define FS_OFFSET_2350_EXFAT_HOTSWAP_PF_SEMAPHORE             0xFDFF18
#define FS_OFFSET_2350_EXFAT_HOTSWAP_PF_CONTEXT_ENTER         0x123150
#define FS_OFFSET_2350_EXFAT_HOTSWAP_PF_CONTEXT_LEAVE         0x123170
#define FS_OFFSET_2350_EXFAT_HOTSWAP_PF_VOLUME_LOCK           0x102E90
#define FS_OFFSET_2350_EXFAT_HOTSWAP_PF_VOLUME_UNLOCK         0x102F20
#define FS_OFFSET_2350_EXFAT_HOTSWAP_PF_VOLUMES               0xFE87B0
#define FS_OFFSET_2350_EXFAT_HOTSWAP_PF_VOLUME_SIZE           0x8D0
#define FS_OFFSET_2350_EXFAT_HOTSWAP_PF_VOL_FLAGS             0x130
#define FS_OFFSET_2350_EXFAT_HOTSWAP_PF_VOL_LOCK              0x138
#define FS_OFFSET_2350_EXFAT_HOTSWAP_PF_VOL_FAT_RING          0xE0
#define FS_OFFSET_2350_EXFAT_HOTSWAP_PF_VOL_DATA_RING         0xE8
#define FS_OFFSET_2350_EXFAT_HOTSWAP_PF_VOL_SFD_COUNT         0x80
#define FS_OFFSET_2350_EXFAT_HOTSWAP_PF_VOL_SFD_ARRAY         0x90
#define FS_OFFSET_2350_EXFAT_HOTSWAP_PF_SFD_SIZE              0x48
#define FS_OFFSET_2350_EXFAT_HOTSWAP_SD_PORT_LOCK             0xFDEB20
#define FS_OFFSET_2350_EXFAT_HOTSWAP_SD_MANAGER_INITIALIZED   0xFDEDE0
#define FS_OFFSET_2350_EXFAT_HOTSWAP_SD_MANAGER               0xFDEE00
#define FS_OFFSET_2350_EXFAT_HOTSWAP_SDMMC_SD_ACTIVATE        0x1CCAD0
#define FS_OFFSET_2350_EXFAT_HOTSWAP_SDMMC_SD_DEACTIVATE      0x1CCAE0
#define FS_OFFSET_2350_EXFAT_HOTSWAP_SDMMC_SD_GET_CID         0x1CCB30

// Nintendo Paths
#define FS_OFFSET_2350_EXFAT_NINTENDO_PATHS \
{ \
    {.opcode_reg = 3, .adrp_offset = 0x00072D9C, .add_rel_offset = 0x00000004}, \
    {.opcode_reg = 3, .adrp_offset = 0x00081BC4, .add_rel_offset = 0x00000004}, \
    {.opcode_reg = 4, .adrp_offset = 0x0008A688, .add_rel_offset = 0x00000004}, \
    {.opcode_reg = 4, .adrp_offset = 0x0009F99C, .add_rel_offset = 0x00000004}, \
    {.opcode_reg = 0, .adrp_offset = 0, .add_rel_offset = 0}, \
}

#endif // __FS_2350_EXFAT_H__