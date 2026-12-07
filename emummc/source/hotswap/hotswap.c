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

/*
 * Hot swap between two Horizon instances sharing the SD card (thermosphere): what FS has to do around a sleep
 * so that the other instance may use the card meanwhile.
 *
 * FS syncs its SD FAT volumes at PSC SleepReady but never drops its SD caches at wake, and expects the card as
 * it left it. Both hooks replace calls in FS's PSC handler, on FS's main thread, while FS keeps its IPC workers
 * parked (no fsp-srv request runs anywhere in FS):
 *  - sleep (call to the device sleep, right after FS synced every mounted SD FAT volume): per mounted SD FAT
 *    volume, check that PrFILE2 has no dirty cache page left, read its partition entry and boot sector (for
 *    the wake check), and drop every cache FS has of it with FS's own helper (PrFILE2's FAT and data pages,
 *    sync mode 2, and the FatFileSystem's 512 KiB block cache). Then power the card down with the sdmmc
 *    Deactivate of the SD port, without telling the SD card manager (its mounts and handle generation stay),
 *    so that the awaken skips its CMD13 probe. Then the original device sleep, then HotSwapFsSleep.
 *  - wake (call to the device awaken): the original device awaken (the SD port is inactive, no probe), then
 *    the sdmmc Activate of the SD port (a full identification), the card's CID against the one at sleep, each
 *    volume's partition entry and boot sector against the ones at sleep. If the card or a volume changed: the
 *    sysMMC instance detaches the SD card (DetachSdCard: every open SD handle in every process fails, the next
 *    open mounts afresh); the emuMMC instance, whose NAND lives on that card, stops. Then HotSwapFsWake.
 *
 * In the emuMMC instance, emummc's own SD driver (all SD I/O goes through it) goes down with the card at sleep.
 * At wake, emummc powers the card off if someone left it on, FS's Activate identifies it, and emummc's driver
 * goes on with the card FS set up, as after FS's Activate at boot; see sdmmc_hotswap_sleep/wake.
 *
 * Not handled here: PrFILE2's open files keep their directory entry, size and cluster positions across the
 * sleep. If the other instance changed a file this instance holds open, the handle reads stale data and may
 * write over clusters the other instance allocated. The sleep hook logs how many files each volume has open;
 * the instances must not change files the other may hold open.
 */

#include <string.h>
#include "hotswap.h"
#include "hotswap_codes.h"
#include "../nx/smc.h"
#include "../emuMMC/emummc.h"
#include "../utils/fatal.h"

#define HOTSWAP_MAX_VOLUMES       4
#define HOTSWAP_SECTOR_SIZE       0x200
#define HOTSWAP_BOOT_COMPARE_SIZE 0x78
#define HOTSWAP_PART_TABLE_OFFSET 0x1BE
#define HOTSWAP_PART_TABLE_SIZE   0x42 // 4 entries and the signature
#define HOTSWAP_CID_SIZE          0x10

// Result of a failed boot sector read that isn't FS's: sector 0 is neither a boot sector nor an MBR
#define HOTSWAP_RESULT_NO_VOLUME  0xFFFFFFFF

// FS objects (FatFileSystem, FS core, SD card manager, mounted SD FAT list node)
#define FAT_LOCK                  0x08
#define FAT_CONTEXT_DRIVE         0x08 // in the cache context (FAT_CACHE_CONTEXT): the PrFILE2 drive
#define FAT_CACHE_CONTEXT         0x30
#define FAT_VTABLE_SYNC           (0x90 / 8)
#define CORE_SD_CREATOR           0x10
#define CORE_SD_FAT_LIST          0x20
#define SD_MANAGER_ACTIVATED      0x15
#define SD_MANAGER_LOCK           0x20
#define FAT_LIST_SENTINEL         0x08
#define FAT_LIST_FIRST            0x10
#define FAT_NODE_NEXT             1
#define FAT_NODE_FAT              3
#define FAT_NODE_CONTROL_BLOCK    4
#define FAT_WRAPPER_INNER         0x08
#define THREAD_CONTEXT_FLAGS      0x20
#define THREAD_CONTEXT_FLAG_SD    4 // what fsp-srv DetachSdCard sets around the call
#define STORAGE_VTABLE_READ       2
#define SHARED_PTR_VTABLE_ON_ZERO 2
#define PF_PAGE_FLAGS_VALID       1
#define PF_PAGE_FLAGS_DIRTY       2
#define PF_PAGE_NEXT              0x40
#define PF_VOL_FLAGS_ATTACHED     1
#define PF_SFD_FLAGS_USED         1

typedef void (*_hs_lock)(void *lock);
typedef void *(*_hs_weak_ptr_lock)(void *control_block);
typedef void (*_hs_weak_ptr_release_weak)(void *control_block);
typedef u8 *(*_hs_thread_context)(void);
typedef u32 (*_hs_sd_detach)(void *creator);
typedef u32 (*_hs_fat_discard_caches)(void *context, bool locked);
typedef u32 (*_hs_fat_sync)(void *fat);
typedef u32 (*_hs_pf_context)(void);
typedef u32 (*_hs_sdmmc_call)(void);
typedef void (*_hs_sdmmc_void)(void);
typedef u32 (*_hs_sdmmc_get_cid)(void *buf, u64 size);
typedef u32 (*_hs_storage_read)(void *storage, s64 offset, void *buf, u64 size);
typedef void (*_hs_vfunc)(void *object);
typedef uint64_t (*_hs_device_power)(void *arg);

typedef struct
{
    bool valid;      // fingerprint taken
    void *fat;       // the FatFileSystem it belongs to
    char drive;
    u64 boot_offset; // byte offset of the boot sector on the card
    u8 part_table[HOTSWAP_PART_TABLE_SIZE];  // zeros when the card has no MBR
    u8 boot[HOTSWAP_BOOT_COMPARE_SIZE];      // runtime-changing fields cleared
} hotswap_volume_t;

typedef struct
{
    void *fat;
    void *control_block;
} hotswap_pin_t;

typedef struct
{
    char text[48];
    unsigned int len;
} hotswap_line_t;

static const fs_hotswap_offsets_t *hs_offsets = NULL;
static uintptr_t hs_base;
static bool hs_emummc_instance;

// Between the sleep and the wake hook
static bool hs_asleep = false;
static bool hs_card_deactivated = false;
static bool hs_cid_valid = false;
static u8 hs_cid[HOTSWAP_CID_SIZE];
static hotswap_volume_t hs_volumes[HOTSWAP_MAX_VOLUMES];
static u32 hs_volume_count = 0;

static u8 __attribute__((aligned(0x40))) hs_sector[HOTSWAP_SECTOR_SIZE];

#define HS_ADDR(offset) ((u8 *)(hs_base + (offset)))
#define HS_FUNC(type, name) ((type)HS_ADDR(hs_offsets->name))

static void _line_str(hotswap_line_t *line, const char *s)
{
    while (*s && line->len < sizeof(line->text) - 1)
        line->text[line->len++] = *s++;
}

static void _line_char(hotswap_line_t *line, char c)
{
    char s[2] = { c, 0 };
    _line_str(line, s);
}

static void _line_hex(hotswap_line_t *line, u64 value)
{
    char s[19];
    int pos = sizeof(s) - 1;

    s[pos] = 0;
    do
    {
        s[--pos] = "0123456789ABCDEF"[value & 0xF];
        value >>= 4;
    } while (value);
    s[--pos] = 'x';
    s[--pos] = '0';

    _line_str(line, &s[pos]);
}

static void _line_dec(hotswap_line_t *line, u32 value)
{
    char s[11];
    int pos = sizeof(s) - 1;

    s[pos] = 0;
    do
    {
        s[--pos] = '0' + (value % 10);
        value /= 10;
    } while (value);

    _line_str(line, &s[pos]);
}

static void _line_init(hotswap_line_t *line, const char *s)
{
    memset(line, 0, sizeof(*line));
    _line_str(line, s);
}

static void _line_log(hotswap_line_t *line)
{
    smcHotSwapLog(line->text);
}

void hotswap_log(const char *text)
{
    hotswap_line_t line;
    _line_init(&line, text);
    _line_log(&line);
}

bool hotswap_is_active(void)
{
    u64 value = 0;
    return smcGetConfig(SplConfigItem_ThermosphereHotSwap, &value) == 0 && (value & 1);
}

void hotswap_init(uintptr_t fs_base, const fs_hotswap_offsets_t *offsets, bool emummc_instance)
{
    hs_base = fs_base;
    hs_offsets = offsets;
    hs_emummc_instance = emummc_instance;
}

static void _shared_ptr_release(void *control_block)
{
    u64 *owners = (u64 *)control_block + 1;

    // libc++: the owner count is one less than the number of owners
    if (__atomic_fetch_sub(owners, 1, __ATOMIC_ACQ_REL) == 0)
    {
        _hs_vfunc *vtable = *(_hs_vfunc **)control_block;
        vtable[SHARED_PTR_VTABLE_ON_ZERO](control_block);
        HS_FUNC(_hs_weak_ptr_release_weak, weak_ptr_release_weak)(control_block);
    }
}

// The FatFileSystem an object of the mounted SD FAT list is, or wraps (FS's wrapper: the FatFileSystem at +0x8),
// NULL for anything else.
static void *_resolve_fat(void *object)
{
    for (int depth = 0; object != NULL && depth < 4; depth++)
    {
        uintptr_t vtable = *(uintptr_t *)object;
        if (vtable == (uintptr_t)HS_ADDR(hs_offsets->fat_vtable))
            return object;
        if (vtable != (uintptr_t)HS_ADDR(hs_offsets->fat_wrapper_vtable))
            return NULL;
        object = *(void **)((u8 *)object + FAT_WRAPPER_INNER);
    }
    return NULL;
}

// Pins every FatFileSystem of the mounted SD FAT list (as FS's own sync does). Returns how many it pinned;
// total: how many the list has.
static u32 _pin_volumes(hotswap_pin_t *pins, u32 *total)
{
    u8 *holder = *(u8 **)(HS_ADDR(hs_offsets->fs_core) + CORE_SD_FAT_LIST);
    u32 count = 0;
    hotswap_line_t line;

    *total = 0;
    _line_init(&line, "pin: list ");
    _line_hex(&line, (uintptr_t)holder - hs_base);
    _line_log(&line);
    if (holder == NULL)
        return 0;

    HS_FUNC(_hs_lock, sdk_mutex_lock)(holder);
    hotswap_log("pin: list locked");
    for (void **node = *(void ***)(holder + FAT_LIST_FIRST); node != (void **)(holder + FAT_LIST_SENTINEL); node = (void **)node[FAT_NODE_NEXT])
    {
        if (node[FAT_NODE_CONTROL_BLOCK] == NULL || node[FAT_NODE_FAT] == NULL)
            continue;

        void *control_block = HS_FUNC(_hs_weak_ptr_lock, weak_ptr_lock)(node[FAT_NODE_CONTROL_BLOCK]);
        if (control_block == NULL)
            continue;

        // Pinned (the node's object alive): what it holds
        void *fat = _resolve_fat(node[FAT_NODE_FAT]);
        if (fat == NULL)
        {
            u8 *object = node[FAT_NODE_FAT];
            _line_init(&line, "pin: not FAT, vt ");
            _line_hex(&line, *(uintptr_t *)object - hs_base);
            if (*(uintptr_t *)object == (uintptr_t)HS_ADDR(hs_offsets->fat_wrapper_vtable) &&
                *(void **)(object + FAT_WRAPPER_INNER) != NULL)
            {
                _line_str(&line, " in ");
                _line_hex(&line, **(uintptr_t **)(object + FAT_WRAPPER_INNER) - hs_base);
            }
            _line_log(&line);
        }
        else
            (*total)++;

        if (fat != NULL && count < HOTSWAP_MAX_VOLUMES)
        {
            pins[count].fat = fat;
            pins[count].control_block = control_block;
            count++;
        }
        else
            _shared_ptr_release(control_block);
    }
    HS_FUNC(_hs_lock, sdk_mutex_unlock)(holder);

    return count;
}

static void _unpin_volumes(hotswap_pin_t *pins, u32 count)
{
    for (u32 i = 0; i < count; i++)
        _shared_ptr_release(pins[i].control_block);
}

static u8 *_pf_volume(char drive)
{
    if (drive >= 'a' && drive <= 'z')
        drive -= 'a' - 'A';

    if (drive < 'A' || drive > 'E')
        return NULL;

    return HS_ADDR(hs_offsets->pf_volumes) + hs_offsets->pf_volume_size * (drive - 'A');
}

static u32 _count_dirty_pages(u8 *head)
{
    u32 dirty = 0;
    u8 *page = head;

    if (head == NULL)
        return 0;

    // Ring of pages, the valid ones first
    do
    {
        u16 flags = *(u16 *)page;
        if (!(flags & PF_PAGE_FLAGS_VALID))
            break;
        if (flags & PF_PAGE_FLAGS_DIRTY)
            dirty++;
        page = *(u8 **)(page + PF_PAGE_NEXT);
    } while (page != NULL && page != head);

    return dirty;
}

// Under the FatFileSystem's lock: dirty pages of the volume's FAT and data caches, and how many files it has
// open (shared file descriptors in use), under PrFILE2's semaphore and the volume's lock.
static u32 _scan_volume(u8 *vol, u32 *open_files)
{
    u32 dirty = 0;
    void *semaphore = HS_ADDR(hs_offsets->pf_semaphore);
    void *vol_lock = vol + hs_offsets->pf_vol_lock;

    *open_files = 0;

    hotswap_log("scan: semaphore");
    HS_FUNC(_hs_lock, semaphore_acquire)(semaphore);
    hotswap_log("scan: context");
    HS_FUNC(_hs_pf_context, pf_context_enter)();
    hotswap_log("scan: volume lock");
    HS_FUNC(_hs_lock, pf_volume_lock)(vol_lock);
    hotswap_log("scan: locked");

    if (*(vol + hs_offsets->pf_vol_flags) & PF_VOL_FLAGS_ATTACHED)
    {
        dirty += _count_dirty_pages(*(u8 **)(vol + hs_offsets->pf_vol_fat_ring));
        dirty += _count_dirty_pages(*(u8 **)(vol + hs_offsets->pf_vol_data_ring));

        u32 sfd_count = *(u32 *)(vol + hs_offsets->pf_vol_sfd_count);
        u8 *sfds = *(u8 **)(vol + hs_offsets->pf_vol_sfd_array);
        for (u32 i = 0; sfds != NULL && i < sfd_count; i++)
        {
            if (*(sfds + i * hs_offsets->pf_sfd_size) & PF_SFD_FLAGS_USED)
                (*open_files)++;
        }
    }

    HS_FUNC(_hs_lock, pf_volume_unlock)(vol_lock);
    HS_FUNC(_hs_pf_context, pf_context_leave)();
    HS_FUNC(_hs_lock, semaphore_release)(semaphore);

    return dirty;
}

static bool _is_boot_sector(const u8 *sector)
{
    return sector[0x1FE] == 0x55 && sector[0x1FF] == 0xAA &&
        (memcmp(sector + 0x03, "EXFAT   ", 8) == 0 || memcmp(sector + 0x52, "FAT32   ", 8) == 0 ||
         memcmp(sector + 0x36, "FAT", 3) == 0);
}

// Reads the volume's partition entry and boot sector through the FatFileSystem's storage (the whole card,
// through its block cache).
static u32 _read_fingerprint(void *fat, hotswap_volume_t *volume)
{
    void *context = *(void **)((u8 *)fat + FAT_CACHE_CONTEXT);
    void *storage = **(void ***)context;
    _hs_storage_read read = (*(_hs_storage_read **)storage)[STORAGE_VTABLE_READ];
    u32 rc;

    rc = read(storage, 0, hs_sector, HOTSWAP_SECTOR_SIZE);
    if (rc != 0)
        return rc;

    volume->boot_offset = 0;
    memset(volume->part_table, 0, sizeof(volume->part_table));

    if (!_is_boot_sector(hs_sector))
    {
        if (hs_sector[0x1FE] != 0x55 || hs_sector[0x1FF] != 0xAA)
            return HOTSWAP_RESULT_NO_VOLUME;

        // MBR: the first used partition entry
        memcpy(volume->part_table, hs_sector + HOTSWAP_PART_TABLE_OFFSET, sizeof(volume->part_table));
        for (int i = 0; i < 4 && volume->boot_offset == 0; i++)
        {
            const u8 *entry = volume->part_table + i * 0x10;
            u32 lba;
            memcpy(&lba, entry + 8, sizeof(lba));
            if (entry[4] != 0 && lba != 0)
                volume->boot_offset = (u64)lba * HOTSWAP_SECTOR_SIZE;
        }
        if (volume->boot_offset == 0)
            return HOTSWAP_RESULT_NO_VOLUME;

        rc = read(storage, volume->boot_offset, hs_sector, HOTSWAP_SECTOR_SIZE);
        if (rc != 0)
            return rc;
        if (!_is_boot_sector(hs_sector))
            return HOTSWAP_RESULT_NO_VOLUME;
    }

    memcpy(volume->boot, hs_sector, sizeof(volume->boot));
    if (memcmp(volume->boot + 0x03, "EXFAT   ", 8) == 0)
    {
        // VolumeFlags (VolumeDirty, MediaFailure) and PercentInUse change at runtime
        volume->boot[0x6A] = 0;
        volume->boot[0x6B] = 0;
        volume->boot[0x70] = 0;
    }
    else
    {
        // FAT16 and FAT32 "reserved" bytes, used as dirty flags
        volume->boot[0x25] = 0;
        volume->boot[0x41] = 0;
    }

    return 0;
}

static u64 _sleep_volume(void *fat, hotswap_volume_t *volume)
{
    u64 reason = HOTSWAP_SLEEP_OK;
    void *fat_lock = (u8 *)fat + FAT_LOCK;
    hotswap_line_t line;

    // The PrFILE2 drive, as FS's own cache discard takes it (see fat_discard_caches)
    char drive = *(char *)(*(u8 **)((u8 *)fat + FAT_CACHE_CONTEXT) + FAT_CONTEXT_DRIVE);
    _line_init(&line, "sleep: drive ");
    _line_hex(&line, (u8)drive);
    _line_log(&line);
    u8 *vol = _pf_volume(drive);
    u32 open_files, dirty, rc;

    memset(volume, 0, sizeof(*volume));
    volume->fat = fat;
    volume->drive = drive;

    if (vol == NULL)
    {
        _line_init(&line, "sleep: no PrFILE2 volume for drive ");
        _line_hex(&line, (u8)drive);
        _line_log(&line);
        return HOTSWAP_CODE(HOTSWAP_SLEEP_BAD_VOLUME, (u8)drive);
    }

    _line_init(&line, "sleep: volume ");
    _line_char(&line, drive);
    _line_str(&line, " fat lock, PrFILE2 volume ");
    _line_hex(&line, (uintptr_t)vol - hs_base);
    _line_log(&line);
    HS_FUNC(_hs_lock, sdk_mutex_lock)(fat_lock);
    dirty = _scan_volume(vol, &open_files);
    HS_FUNC(_hs_lock, sdk_mutex_unlock)(fat_lock);

    if (dirty)
    {
        // FS's sync at SleepReady should have left none: sync again (it takes the lock itself), then recheck
        _line_init(&line, "sleep: ");
        _line_char(&line, drive);
        _line_str(&line, ": dirty pages ");
        _line_dec(&line, dirty);
        _line_str(&line, ", syncing");
        _line_log(&line);

        _hs_fat_sync sync = (*(_hs_fat_sync **)fat)[FAT_VTABLE_SYNC];
        rc = sync(fat);

        HS_FUNC(_hs_lock, sdk_mutex_lock)(fat_lock);
        dirty = _scan_volume(vol, &open_files);
        HS_FUNC(_hs_lock, sdk_mutex_unlock)(fat_lock);

        if (dirty)
        {
            _line_init(&line, "sleep: still dirty, sync ");
            _line_hex(&line, rc);
            _line_log(&line);
            reason = HOTSWAP_CODE(HOTSWAP_SLEEP_DIRTY_CACHE, ((u32)(u8)drive << 24) | (dirty & 0xFFFFFF));
        }
    }

    _line_init(&line, "sleep: ");
    _line_char(&line, drive);
    _line_str(&line, ": open files ");
    _line_dec(&line, open_files);
    _line_log(&line);

    HS_FUNC(_hs_lock, sdk_mutex_lock)(fat_lock);

    // Read through the block cache before it's dropped: what we see is what this instance has written
    rc = _read_fingerprint(fat, volume);
    if (rc == 0)
        volume->valid = true;
    else
    {
        _line_init(&line, "sleep: boot sector read ");
        _line_hex(&line, rc);
        _line_log(&line);
        if (reason == HOTSWAP_SLEEP_OK)
            reason = HOTSWAP_CODE(HOTSWAP_SLEEP_VOLUME_UNREADABLE, rc);
    }

    // FS's own helper: PrFILE2 sync mode 2 (drop clean FAT and data pages), then the block cache's
    // OperateRange(Invalidate)
    HS_FUNC(_hs_fat_discard_caches, fat_discard_caches)(*(void **)((u8 *)fat + FAT_CACHE_CONTEXT), false);

    HS_FUNC(_hs_lock, sdk_mutex_unlock)(fat_lock);

    return reason;
}

static u64 _sleep_volumes(void)
{
    hotswap_pin_t pins[HOTSWAP_MAX_VOLUMES];
    u64 reason = HOTSWAP_SLEEP_OK;
    u32 total;
    u32 count = _pin_volumes(pins, &total);
    hotswap_line_t line;
    _line_init(&line, "pin: volumes ");
    _line_dec(&line, count);
    _line_str(&line, " of ");
    _line_dec(&line, total);
    _line_log(&line);

    hs_volume_count = count;
    for (u32 i = 0; i < count; i++)
    {
        u64 volume_reason = _sleep_volume(pins[i].fat, &hs_volumes[i]);
        if (reason == HOTSWAP_SLEEP_OK)
            reason = volume_reason;
    }

    _unpin_volumes(pins, count);

    if (total > count && reason == HOTSWAP_SLEEP_OK)
        reason = HOTSWAP_CODE(HOTSWAP_SLEEP_TOO_MANY_VOLUMES, total);

    return reason;
}

// Powers the card down, the SD card manager unaware (activated flag and handle generation stay), under FS's
// SD port lock and the manager's lock, as FS's own device sleep.
static u64 _power_down(void)
{
    u64 reason = HOTSWAP_SLEEP_OK;
    u8 *manager = HS_ADDR(hs_offsets->sd_manager);
    void *port_lock = HS_ADDR(hs_offsets->sd_port_lock);

    hs_card_deactivated = false;
    hs_cid_valid = false;

    HS_FUNC(_hs_lock, sdk_mutex_lock)(port_lock);
    if (*HS_ADDR(hs_offsets->sd_manager_initialized) == 1)
    {
        HS_FUNC(_hs_lock, rw_lock_write_acquire)(manager + SD_MANAGER_LOCK);
        if (manager[SD_MANAGER_ACTIVATED] == 1)
        {
            u32 rc = HS_FUNC(_hs_sdmmc_get_cid, sdmmc_sd_get_cid)(hs_cid, sizeof(hs_cid));
            if (rc == 0)
                hs_cid_valid = true;
            else
                reason = HOTSWAP_CODE(HOTSWAP_SLEEP_CID_UNREADABLE, rc);

            u64 deactivate_reason;
            if (hs_emummc_instance)
                deactivate_reason = sdmmc_hotswap_sleep(true);
            else
            {
                // Returns nothing (FS's own callers don't look at w0)
                HS_FUNC(_hs_sdmmc_void, sdmmc_sd_deactivate)();
                deactivate_reason = HOTSWAP_SLEEP_OK;
            }
            if (reason == HOTSWAP_SLEEP_OK)
                reason = deactivate_reason;

            // Even if it failed: the wake hook activates the card again and checks it
            hs_card_deactivated = true;
        }
        HS_FUNC(_hs_lock, rw_lock_write_release)(manager + SD_MANAGER_LOCK);
    }
    HS_FUNC(_hs_lock, sdk_mutex_unlock)(port_lock);

    // emuMMC instance: our driver uses the card for the NAND even when FS doesn't
    if (hs_emummc_instance && !hs_card_deactivated)
    {
        u64 end_reason = sdmmc_hotswap_sleep(false);
        if (reason == HOTSWAP_SLEEP_OK)
            reason = end_reason;
    }

    return reason;
}

uint64_t hotswap_sleep_hook(void *arg)
{
    hotswap_line_t line;
    hotswap_log("sleep: syncing the SD volumes");
    u64 reason = _sleep_volumes();
    _line_init(&line, "sleep: volumes ");
    _line_hex(&line, reason);
    _line_str(&line, ", powering the card down");
    _line_log(&line);
    u64 power_reason = _power_down();
    if (reason == HOTSWAP_SLEEP_OK)
        reason = power_reason;

    hs_asleep = true;

    uint64_t ret = HS_FUNC(_hs_device_power, sleep_target)(arg);

    _line_init(&line, "sleep: result ");
    _line_hex(&line, reason);
    _line_str(&line, hs_card_deactivated ? ", card off" : ", card unused");
    _line_log(&line);
    smcHotSwapFsSleep(reason);

    return ret;
}

// Under FS's SD port lock and the manager's lock, as FS's own device awaken
static u64 _reactivate(void)
{
    u64 result = HOTSWAP_WAKE_OK;
    u8 *manager = HS_ADDR(hs_offsets->sd_manager);
    void *port_lock = HS_ADDR(hs_offsets->sd_port_lock);
    u8 cid[HOTSWAP_CID_SIZE];

    HS_FUNC(_hs_lock, sdk_mutex_lock)(port_lock);
    HS_FUNC(_hs_lock, rw_lock_write_acquire)(manager + SD_MANAGER_LOCK);

    // emuMMC instance: through emummc's controller open hook, which takes its locks
    u32 rc = HS_FUNC(_hs_sdmmc_call, sdmmc_sd_activate)();
    if (rc != 0)
        result = HOTSWAP_CODE(HOTSWAP_WAKE_ACTIVATE_FAILED, rc);
    else if ((rc = HS_FUNC(_hs_sdmmc_get_cid, sdmmc_sd_get_cid)(cid, sizeof(cid))) != 0)
        result = HOTSWAP_CODE(HOTSWAP_WAKE_CID_UNREADABLE, rc);
    else if (hs_cid_valid && memcmp(cid, hs_cid, sizeof(cid)) != 0)
        result = HOTSWAP_CODE(HOTSWAP_WAKE_CID_CHANGED, 0);

    HS_FUNC(_hs_lock, rw_lock_write_release)(manager + SD_MANAGER_LOCK);
    HS_FUNC(_hs_lock, sdk_mutex_unlock)(port_lock);

    return result;
}

static u64 _check_volumes(void)
{
    hotswap_pin_t pins[HOTSWAP_MAX_VOLUMES];
    u64 result = HOTSWAP_WAKE_OK;
    hotswap_volume_t now;
    hotswap_line_t line;
    u32 total;
    u32 count = _pin_volumes(pins, &total);

    for (u32 i = 0; i < count && result == HOTSWAP_WAKE_OK; i++)
    {
        hotswap_volume_t *then = NULL;
        for (u32 j = 0; j < hs_volume_count; j++)
        {
            if (hs_volumes[j].fat == pins[i].fat && hs_volumes[j].valid)
                then = &hs_volumes[j];
        }
        if (then == NULL)
            continue;

        void *fat_lock = (u8 *)pins[i].fat + FAT_LOCK;
        HS_FUNC(_hs_lock, sdk_mutex_lock)(fat_lock);
        u32 rc = _read_fingerprint(pins[i].fat, &now);
        HS_FUNC(_hs_lock, sdk_mutex_unlock)(fat_lock);

        if (rc != 0)
            result = HOTSWAP_CODE(HOTSWAP_WAKE_VOLUME_UNREADABLE, rc);
        else if (now.boot_offset != then->boot_offset ||
                 memcmp(now.part_table, then->part_table, sizeof(now.part_table)) != 0 ||
                 memcmp(now.boot, then->boot, sizeof(now.boot)) != 0)
            result = HOTSWAP_CODE(HOTSWAP_WAKE_VOLUME_CHANGED, (u8)then->drive);

        _line_init(&line, "wake: ");
        _line_char(&line, then->drive);
        _line_str(&line, rc ? ": boot sector read " : ": boot sector ");
        if (rc)
            _line_hex(&line, rc);
        else
            _line_str(&line, result == HOTSWAP_WAKE_OK ? "same" : "changed");
        _line_log(&line);
    }

    _unpin_volumes(pins, count);

    return result;
}

static u64 _detach_sd_card(void)
{
    hotswap_line_t line;
    void *creator = *(void **)(HS_ADDR(hs_offsets->fs_core) + CORE_SD_CREATOR);
    u8 *context = HS_FUNC(_hs_thread_context, thread_context)();
    u32 flags = 0;

    // As fsp-srv's DetachSdCard around its call
    if (context != NULL)
    {
        flags = *(u32 *)(context + THREAD_CONTEXT_FLAGS);
        *(u32 *)(context + THREAD_CONTEXT_FLAGS) = flags | THREAD_CONTEXT_FLAG_SD;
    }
    u32 rc = HS_FUNC(_hs_sd_detach, sd_detach)(creator);
    if (context != NULL)
        *(u32 *)(context + THREAD_CONTEXT_FLAGS) = flags;

    _line_init(&line, "wake: DetachSdCard ");
    _line_hex(&line, rc);
    _line_log(&line);

    return HOTSWAP_WAKE_ACTION(rc ? HOTSWAP_WAKE_ACTION_DETACH_FAILED : HOTSWAP_WAKE_ACTION_DETACHED);
}

uint64_t hotswap_wake_hook(void *arg)
{
    hotswap_line_t line;
    u64 result = HOTSWAP_WAKE_OK;

    uint64_t ret = HS_FUNC(_hs_device_power, wake_target)(arg);

    if (!hs_asleep)
        return ret;
    hs_asleep = false;

    if (hs_card_deactivated)
    {
        // emuMMC instance: from a power-off, so that FS's Activate identifies the card from scratch
        if (hs_emummc_instance)
            sdmmc_hotswap_wake_power_off();
        result = _reactivate();
    }

    // emuMMC instance: our driver again, before anything reads the card (the volume check reads through it)
    if (result == HOTSWAP_WAKE_OK && hs_emummc_instance && !sdmmc_hotswap_wake(hs_card_deactivated))
        result = HOTSWAP_CODE(HOTSWAP_WAKE_EMUMMC_REINIT_FAILED, 0);

    if (result == HOTSWAP_WAKE_OK)
        result = _check_volumes();

    if (result != HOTSWAP_WAKE_OK)
    {
        if (hs_emummc_instance)
            result |= HOTSWAP_WAKE_ACTION(HOTSWAP_WAKE_ACTION_FATAL);
        else
            result |= _detach_sd_card();
    }

    _line_init(&line, "wake: result ");
    _line_hex(&line, result);
    _line_log(&line);
    smcHotSwapFsWake(result);

    // emuMMC instance: the NAND image is on a card we can't trust any more
    if (HOTSWAP_ACTION_GET(result) == HOTSWAP_WAKE_ACTION_FATAL)
        fatal_abort(HOTSWAP_CODE_GET(result) == HOTSWAP_WAKE_EMUMMC_REINIT_FAILED ? Fatal_InitSD : Fatal_HotSwapCardChanged);

    return ret;
}
