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

#include "defines.hpp"

namespace ams::hvisor {

    /*
        What whoever loads us has to tell us, and what it has to know about us.

        This lives at the very start of the image, right after the two entrypoints (coldboot at +0,
        warmboot/other cores at +4, see start.s). The offsets below are part of that interface:
        the loader patches the image before running it.

        Memory for the secondary guests (and us, if requiredMemorySize isn't 0) has to be set aside by
        the loader, and hidden from the primary guest. Layout of that memory, in order: what we need
        (requiredMemorySize), each secondary guest's RAM (secondaryGuestMemorySize each), the alternate
        area (alternateAreaSize), the stash (stashSize), the DMA window (dmaWindowSize). The loader may also
        leave it out (reservedMemorySize = 0), in which case no secondary guest is started.

        The loader has devices kept out of all of that memory but the DMA window, which is at its very end
        (reservedMemoryAddress + reservedMemorySize - dmaWindowSize): only buffers devices have to reach go
        there, never code, page tables or anything else whose corruption matters, since the primary guest can
        DMA into the window through any device it controls. What we read back from it is untrusted.
    */
    struct BootInfo {
        // From the loader:

        // +0x08: entrypoint of the primary guest
        u64 kernelEntrypoint;

        // +0x10: where we should run from, if not from where we were loaded (0). On coldboot, we move
        // ourselves there. This is how we get to live in memory our loader can't reach.
        u64 loadAddress;

        // +0x18, +0x20: the memory set aside (see above). 2MB-aligned, and not crossing a 1GB boundary.
        u64 reservedMemoryAddress;
        u64 reservedMemorySize;

        // +0x28, +0x30: image of the first secondary guest (see hvisor_guest_image.hpp), wherever the loader
        // could put it in DRAM. On coldboot, we put it into that guest's RAM before running anything else.
        u64 guestImageAddress;
        u64 guestImageSize;

        // For the loader, known at build time:

        // +0x38: how much of the reserved memory we need for ourselves (at its start). 0 means none:
        // we run from fixed addresses instead.
        u64 requiredMemorySize;

        // +0x40: number of guests we were built for, the primary one included
        u64 numGuests;

        // +0x48: RAM of each secondary guest, multiple of 2MB
        u64 secondaryGuestMemorySize;

        // +0x50: size of the DMA window (see above), multiple of 2MB, 0 for none
        u64 dmaWindowSize;

        // From the loader again:

        // +0x58: size of the alternate area (see above), multiple of 2MB, 0 if there's no hot swap. Holds the
        // image of the other Horizon instance's kernel and initial processes (see hot swap), which the loader
        // leaves at alternateImageAddress, and we copy there on coldboot.
        u64 alternateAreaSize;

        // +0x60: where in DRAM (below 4GB) the loader left the other Horizon instance's image (which carries its
        // own header and size), to be copied to the alternate area on coldboot; 0 if none.
        u64 alternateImageAddress;

        // +0x68: size of the stash (see above), multiple of 2MB, 0 if there's no hot swap: the instances' RAM images
        // while they're asleep (see SdCard::SwapRam)
        u64 stashSize;

        // +0x70: the SoC's microsecond counter (TIMERUS) at each step of the loader's boot (fusee's BootStep), 0 for
        // a step not reached; for the boot profile (see hvisor_boot_profile.hpp)
        static constexpr size_t MaxLoaderMarks = 24;
        u32 loaderMarks[MaxLoaderMarks];
    };
    static_assert(std::is_standard_layout_v<BootInfo>);
    static_assert(sizeof(BootInfo) == 0xC8);

    // start.s
    extern BootInfo bootInfo;

}
