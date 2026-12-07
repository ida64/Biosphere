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

#include "hvisor_guest_image.hpp"

namespace ams::hvisor {

    namespace {

        // Both ranges are within their buffer, without overflowing
        bool IsWithin(u64 offset, u64 size, u64 bufferSize)
        {
            return offset <= bufferSize && size <= bufferSize - offset;
        }

    }

    GuestBootParameters LoadGuestImage(const u8 *image, size_t imageSize, uintptr_t ramIpa, uintptr_t ramPa, size_t ramSize)
    {
        u8 *ram = reinterpret_cast<u8 *>(ramPa);

        GuestImageHeader header{};
        if (imageSize >= sizeof(header)) {
            std::memcpy(&header, image, sizeof(header));
        }

        if (header.magic != GuestImageHeader::Magic) {
            ENSURE2(IsWithin(RawImageOffset, imageSize, ramSize), "guest image too big (0x%lx)\n", imageSize);
            std::memcpy(ram + RawImageOffset, image, imageSize);
            return { ramIpa + RawImageOffset, 0 };
        }

        const size_t headerSize = sizeof(header) + header.numSections * sizeof(GuestImageHeader::Section);
        ENSURE2(header.numSections <= GuestImageHeader::MaxSections && headerSize <= imageSize, "bad guest image header\n");
        ENSURE2(header.entrypointOffset < ramSize, "bad guest entrypoint\n");
        ENSURE2(header.argumentOffset == GuestImageHeader::NoArgument || header.argumentOffset < ramSize, "bad guest argument\n");

        for (u32 i = 0; i < header.numSections; i++) {
            GuestImageHeader::Section section;
            std::memcpy(&section, image + sizeof(header) + i * sizeof(section), sizeof(section));
            ENSURE2(
                IsWithin(section.imageOffset, section.size, imageSize) && IsWithin(section.ramOffset, section.size, ramSize),
                "bad guest image section %u\n", i
            );
            std::memcpy(ram + section.ramOffset, image + section.imageOffset, section.size);
        }

        const u64 argument = header.argumentOffset == GuestImageHeader::NoArgument ? 0 : ramIpa + header.argumentOffset;
        return { ramIpa + header.entrypointOffset, argument };
    }

}
