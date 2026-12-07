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
#ifndef __FS_2350_H__
#define __FS_2350_H__

// Accessor vtable getters
#define FS_OFFSET_2350_SDMMC_ACCESSOR_GC   0x1B3650
#define FS_OFFSET_2350_SDMMC_ACCESSOR_SD   0x1B5650
#define FS_OFFSET_2350_SDMMC_ACCESSOR_NAND 0x1B3C80

// Hooks
#define FS_OFFSET_2350_SDMMC_WRAPPER_READ  0x1AF580
#define FS_OFFSET_2350_SDMMC_WRAPPER_WRITE 0x1AF5E0
#define FS_OFFSET_2350_RTLD                0x2F520
#define FS_OFFSET_2350_RTLD_DESTINATION    ((uintptr_t)(INT64_C(-0x4C)))

#define FS_OFFSET_2350_CLKRST_SET_MIN_V_CLK_RATE 0x1D27F0

// Misc funcs
#define FS_OFFSET_2350_LOCK_MUTEX          0x1A80A0
#define FS_OFFSET_2350_UNLOCK_MUTEX        0x1A80F0

#define FS_OFFSET_2350_SDMMC_WRAPPER_CONTROLLER_OPEN  0x1AF540
#define FS_OFFSET_2350_SDMMC_WRAPPER_CONTROLLER_CLOSE 0x1AF560

// Misc Data
#define FS_OFFSET_2350_SD_MUTEX            0xFF5408
#define FS_OFFSET_2350_NAND_MUTEX          0xFF0D70
#define FS_OFFSET_2350_ACTIVE_PARTITION    0xFF0DB0
#define FS_OFFSET_2350_SDMMC_DAS_HANDLE    0xFD2BE8

// NOPs
#define FS_OFFSET_2350_SD_DAS_INIT         0x2CA98

// Hot swap (see hotswap/hotswap.c): PSC handler call sites and what the hooks use
#define FS_OFFSET_2350_HOTSWAP_SLEEP_CALL               0x2D8A8
#define FS_OFFSET_2350_HOTSWAP_SLEEP_TARGET             0x2CE90
#define FS_OFFSET_2350_HOTSWAP_WAKE_CALL                0x2D860
#define FS_OFFSET_2350_HOTSWAP_WAKE_TARGET              0x2CE10
#define FS_OFFSET_2350_HOTSWAP_SDK_MUTEX_LOCK           0x1A8350
#define FS_OFFSET_2350_HOTSWAP_SDK_MUTEX_UNLOCK         0x1A8370
#define FS_OFFSET_2350_HOTSWAP_RW_LOCK_WRITE_ACQUIRE    0x1A8210
#define FS_OFFSET_2350_HOTSWAP_RW_LOCK_WRITE_RELEASE    0x1A8220
#define FS_OFFSET_2350_HOTSWAP_SEMAPHORE_ACQUIRE        0x1A8470
#define FS_OFFSET_2350_HOTSWAP_SEMAPHORE_RELEASE        0x1A8510
#define FS_OFFSET_2350_HOTSWAP_WEAK_PTR_LOCK            0x1DBAC0
#define FS_OFFSET_2350_HOTSWAP_WEAK_PTR_RELEASE_WEAK    0x1DBA80
#define FS_OFFSET_2350_HOTSWAP_THREAD_CONTEXT           0x172B10
#define FS_OFFSET_2350_HOTSWAP_FS_CORE                  0xFD0438
#define FS_OFFSET_2350_HOTSWAP_SD_DETACH                0xDA340
#define FS_OFFSET_2350_HOTSWAP_FAT_DISCARD_CACHES       0xE3030
#define FS_OFFSET_2350_HOTSWAP_FAT_VTABLE               0x24B348
#define FS_OFFSET_2350_HOTSWAP_FAT_WRAPPER_VTABLE       0x2526A8
#define FS_OFFSET_2350_HOTSWAP_PF_SEMAPHORE             0xFD2F18
#define FS_OFFSET_2350_HOTSWAP_PF_CONTEXT_ENTER         0x1185B0
#define FS_OFFSET_2350_HOTSWAP_PF_CONTEXT_LEAVE         0x1185D0
#define FS_OFFSET_2350_HOTSWAP_PF_VOLUME_LOCK           0x101750
#define FS_OFFSET_2350_HOTSWAP_PF_VOLUME_UNLOCK         0x1017E0
#define FS_OFFSET_2350_HOTSWAP_PF_VOLUMES               0xFD7700
#define FS_OFFSET_2350_HOTSWAP_PF_VOLUME_SIZE           0x640
#define FS_OFFSET_2350_HOTSWAP_PF_VOL_FLAGS             0x118
#define FS_OFFSET_2350_HOTSWAP_PF_VOL_LOCK              0x120
#define FS_OFFSET_2350_HOTSWAP_PF_VOL_FAT_RING          0xC8
#define FS_OFFSET_2350_HOTSWAP_PF_VOL_DATA_RING         0xD0
#define FS_OFFSET_2350_HOTSWAP_PF_VOL_SFD_COUNT         0x68
#define FS_OFFSET_2350_HOTSWAP_PF_VOL_SFD_ARRAY         0x78
#define FS_OFFSET_2350_HOTSWAP_PF_SFD_SIZE              0x38
#define FS_OFFSET_2350_HOTSWAP_SD_PORT_LOCK             0xFD1B20
#define FS_OFFSET_2350_HOTSWAP_SD_MANAGER_INITIALIZED   0xFD1DE0
#define FS_OFFSET_2350_HOTSWAP_SD_MANAGER               0xFD1E00
#define FS_OFFSET_2350_HOTSWAP_SDMMC_SD_ACTIVATE        0x1C18D0
#define FS_OFFSET_2350_HOTSWAP_SDMMC_SD_DEACTIVATE      0x1C18E0
#define FS_OFFSET_2350_HOTSWAP_SDMMC_SD_GET_CID         0x1C1930

// Nintendo Paths
#define FS_OFFSET_2350_NINTENDO_PATHS \
{ \
    {.opcode_reg = 3, .adrp_offset = 0x00072D8C, .add_rel_offset = 0x00000004}, \
    {.opcode_reg = 3, .adrp_offset = 0x00081BB4, .add_rel_offset = 0x00000004}, \
    {.opcode_reg = 4, .adrp_offset = 0x0008A678, .add_rel_offset = 0x00000004}, \
    {.opcode_reg = 4, .adrp_offset = 0x0009F98C, .add_rel_offset = 0x00000004}, \
    {.opcode_reg = 0, .adrp_offset = 0, .add_rel_offset = 0}, \
}

#endif // __FS_2350_H__
