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

#include "../../defines.hpp"

/*
    Debugging aid for when there is no UART to be had (SCREEN_LOG=1): the log goes to the screen.

    This relies on the bootloader leaving the display on, showing its framebuffer (fusee does when asked to,
    "hypervisor_screen_log" in exosphere.ini), and draws text in it the same way fusee does.

    That framebuffer is ordinary memory the guest knows nothing about (on a 4GB console, it ends up in
    the pool Horizon keeps for applications): do not use this for anything but looking at how far boot goes.
*/

namespace ams::hvisor::platform {

    // Identity-mapped, see MemoryMap::SetupMmu
    constexpr inline uintptr_t ScreenLogFrameBufferAddress = 0xC0400000ul;

    // Scrolling text, below the status line
    void ScreenLogWrite(const char *str);

    // The first line is split in as many fixed slots as there are cores
    void ScreenLogSetStatus(u32 slot, const char *str);

    // Writes "name value" (value in hexadecimal) over line number "row" of the screen, using nothing
    // but the framebuffer: for crash handlers, which can't rely on anything else working.
    void ScreenLogShowValue(u32 row, const char *name, u64 value);

}
