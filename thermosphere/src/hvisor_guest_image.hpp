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
        What a secondary guest runs, as given to us by the boot chain. Either:
            - a raw binary, put at the start of the guest's RAM + RawImageOffset and entered there with x0 = 0;
            - or several pieces (for Linux: the kernel, its device tree, its initramfs), described by the header below,
              and entered at RAM + entrypointOffset, with x0 = RAM + argumentOffset (x0 = 0 if that's NoArgument).
        Offsets in the image are from its start, offsets in RAM from the start of the guest's RAM. All in bytes,
        little-endian (see tools/make_guest_image.py).
    */
    struct GuestImageHeader {
        static constexpr u32 Magic = 0x31474854; // "THG1"
        static constexpr u64 NoArgument = ~0ul;
        static constexpr u32 MaxSections = 8;

        struct Section {
            u64 ramOffset;
            u64 imageOffset;
            u64 size;
        };

        u32 magic;
        u32 numSections;
        u64 entrypointOffset;
        u64 argumentOffset;
        Section sections[];
    };

    constexpr inline size_t RawImageOffset = 0x100000;

    struct GuestBootParameters {
        uintptr_t entrypoint;
        u64 argument;
    };

    /*
        Puts the image into the guest's RAM, which has to be mapped (as well as the image) at ramPa.
        Returns where to enter the guest and with what x0, as guest addresses.
    */
    GuestBootParameters LoadGuestImage(const u8 *image, size_t imageSize, uintptr_t ramIpa, uintptr_t ramPa, size_t ramSize);

}
