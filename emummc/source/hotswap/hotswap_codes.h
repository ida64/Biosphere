/*
 * Copyright (c) 2026 Atmosphere-NX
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

#ifndef __HOTSWAP_CODES_H__
#define __HOTSWAP_CODES_H__

/*
 * What FS tells thermosphere (hotswap.c) in x1 of its secure monitor calls:
 *  - 0xC6000010 HotSwapFsSleep, at the end of the sleep hook: a reason code, 0 if FS dropped its SD caches
 *    and powered the card down (the other instance may have the card), else why the swap must be refused.
 *  - 0xC6000011 HotSwapFsWake, at the end of the wake hook: 0 if FS re-activated the card and found the same
 *    card and volumes, else what it found and what it did about it.
 *
 * Layout of both: bits 0-15 the code, bits 16-23 the action (wake only), bits 32-63 a detail (a result, a
 * count or a drive letter, see each code).
 */

#define HOTSWAP_CODE(code, detail)  ((u64)(code) | ((u64)(u32)(detail) << 32))
#define HOTSWAP_CODE_GET(value)     ((u32)(value) & 0xFFFF)
#define HOTSWAP_ACTION_GET(value)   (((u32)(value) >> 16) & 0xFF)
#define HOTSWAP_DETAIL_GET(value)   ((u32)((value) >> 32))

/* HotSwapFsSleep reasons. */
#define HOTSWAP_SLEEP_OK                     0
/* A mounted SD FAT volume still had dirty PrFILE2 cache pages after FS's sync and ours.                     */
/* Detail: drive letter << 24 | number of dirty pages.                                                     */
#define HOTSWAP_SLEEP_DIRTY_CACHE            1
/* More mounted SD FAT volumes than the hooks keep track of (HOTSWAP_MAX_VOLUMES). Detail: how many.        */
#define HOTSWAP_SLEEP_TOO_MANY_VOLUMES       2
/* A mounted SD FAT volume's drive letter has no PrFILE2 volume (A to E). Detail: drive letter.             */
#define HOTSWAP_SLEEP_BAD_VOLUME             3
/* Reading a volume's boot sectors (fingerprint for the wake check) failed. Detail: FS result.              */
#define HOTSWAP_SLEEP_VOLUME_UNREADABLE      4
/* Reading the card's CID (for the wake check) failed. Detail: sdmmc result.                                */
#define HOTSWAP_SLEEP_CID_UNREADABLE         5
/* FS's sdmmc Deactivate of the SD port failed: the card may still be powered. Detail: sdmmc result.        */
#define HOTSWAP_SLEEP_DEACTIVATE_FAILED      6
/* emuMMC instance, file-based: writing back emummc's own FatFs window failed. Detail: FatFs FRESULT.       */
#define HOTSWAP_SLEEP_EMUMMC_SYNC_FAILED     7
/* emuMMC instance, FS didn't have the card active: emummc's driver couldn't power it down.                */
#define HOTSWAP_SLEEP_EMUMMC_END_FAILED      8

/* HotSwapFsWake findings. */
#define HOTSWAP_WAKE_OK                      0
/* FS's sdmmc Activate of the SD port (full identification) failed. Detail: sdmmc result.                   */
#define HOTSWAP_WAKE_ACTIVATE_FAILED         1
/* Reading the re-activated card's CID failed. Detail: sdmmc result.                                        */
#define HOTSWAP_WAKE_CID_UNREADABLE          2
/* The card's CID isn't the one it had at sleep: another card.                                              */
#define HOTSWAP_WAKE_CID_CHANGED             3
/* Reading a volume's boot sectors failed. Detail: FS result.                                              */
#define HOTSWAP_WAKE_VOLUME_UNREADABLE       4
/* A volume's partition entry or boot sector isn't the one it had at sleep (reformatted, repartitioned).   */
/* Detail: drive letter.                                                                                   */
#define HOTSWAP_WAKE_VOLUME_CHANGED          5
/* emuMMC instance: emummc's own SD driver couldn't initialize the card again.                             */
#define HOTSWAP_WAKE_EMUMMC_REINIT_FAILED    6

/* HotSwapFsWake actions (bits 16-23), when the finding isn't HOTSWAP_WAKE_OK. */
#define HOTSWAP_WAKE_ACTION_NONE             0
/* sysMMC instance: FS ran DetachSdCard: every SD file system, file and directory any process had open now   */
/* fails with 2002-2498, and the next OpenSdCardFileSystem activates the card and mounts it afresh.          */
#define HOTSWAP_WAKE_ACTION_DETACHED         1
/* sysMMC instance: DetachSdCard failed (its result is in the log).                                        */
#define HOTSWAP_WAKE_ACTION_DETACH_FAILED    2
/* emuMMC instance: its NAND lives on that card, so FS stops (fatal error) right after this call.          */
#define HOTSWAP_WAKE_ACTION_FATAL            3

#define HOTSWAP_WAKE_ACTION(action)          ((u64)(action) << 16)

#endif /* __HOTSWAP_CODES_H__ */
