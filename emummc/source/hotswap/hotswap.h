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

#ifndef __HOTSWAP_H__
#define __HOTSWAP_H__

#include <stdint.h>
#include <stdbool.h>
#include "../FS/FS_offsets.h"

// Whether thermosphere runs hot swap (config item 65103, bit 0). Without thermosphere, the secure monitor
// rejects the item.
bool hotswap_is_active(void);

// Sets the hooks up for FS at fs_base; emummc_instance: emummc emulates the NAND from the SD card.
void hotswap_init(uintptr_t fs_base, const fs_hotswap_offsets_t *offsets, bool emummc_instance);

// Appends a line (up to 47 characters, the rest is cut) to thermosphere's log.
void hotswap_log(const char *text);

// Replace FS's PSC handler calls to the device sleep and awaken (see hotswap.c).
uint64_t hotswap_sleep_hook(void *arg);
uint64_t hotswap_wake_hook(void *arg);

#endif /* __HOTSWAP_H__ */
