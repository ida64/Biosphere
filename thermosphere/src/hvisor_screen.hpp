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

    // The image the panel shows, as the primary guest left it: upright (the display hardware takes care of the
    // panel's rotation), and either one line after the other or laid out in NVIDIA's "block linear" tiles (GOBs
    // of 64 bytes by 8 lines, stacked into blocks of 2^blockHeightLog2 GOBs).
    struct Screen {
        enum Format : u32 {
            Format_Rgb565,      // 16 bits: red in the top 5, blue in the bottom 5
            Format_Rgba8888,    // red, green, blue, alpha bytes
            Format_Bgra8888,    // blue, green, red, alpha bytes
        };

        u32 width;
        u32 height;
        u32 stride;             // bytes per line; for block linear, the width of a line of blocks
        u32 blockHeightLog2;
        bool blockLinear;
        Format format;
        size_t size;

        constexpr u32 GetBytesPerPixel() const
        {
            return format == Format_Rgb565 ? 2 : 4;
        }

        // An opaque pixel of ours, from 0xRRGGBB
        constexpr u32 FromRgb(u32 rgb) const
        {
            switch (format) {
                case Format_Rgb565:     return (rgb >> 8 & 0xF800) | (rgb >> 5 & 0x07E0) | (rgb >> 3 & 0x001F);
                case Format_Rgba8888:   return 0xFF000000 | (rgb & 0xFF) << 16 | (rgb & 0xFF00) | (rgb >> 16 & 0xFF);
                default:                return 0xFF000000 | rgb;
            }
        }

        // 0xRRGGBB, from a pixel of the screen's
        constexpr u32 ToRgb(u32 pixel) const
        {
            switch (format) {
                case Format_Rgb565: {
                    const u32 r = pixel >> 11 & 31, g = pixel >> 5 & 63, b = pixel & 31;
                    return (r << 3 | r >> 2) << 16 | (g << 2 | g >> 4) << 8 | (b << 3 | b >> 2);
                }
                case Format_Rgba8888:   return (pixel & 0xFF) << 16 | (pixel & 0xFF00) | (pixel >> 16 & 0xFF);
                default:                return pixel & 0xFFFFFF;
            }
        }

        constexpr size_t GetOffset(u32 x, u32 y) const
        {
            const u32 xBytes = GetBytesPerPixel() * x;
            if (!blockLinear) {
                return static_cast<size_t>(y) * stride + xBytes;
            }

            const u32 linesPerBlockLog2 = 3 + blockHeightLog2;
            const size_t block = static_cast<size_t>(y >> linesPerBlockLog2) * (stride / 64) + xBytes / 64;
            const u32 gob = (y >> 3) & ((1u << blockHeightLog2) - 1);
            const u32 inGob = ((xBytes & 63) >> 5) * 256 + ((y & 7) >> 1) * 64 + ((xBytes & 31) >> 4) * 32 + (y & 1) * 16 + (xBytes & 15);
            return (block << (9 + blockHeightLog2)) + gob * 512 + inGob;
        }
    };

}
