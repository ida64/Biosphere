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

#if THERMOSPHERE_SCREEN_LOG

#include <mutex>

#include "hvisor_platform_tegra_screen_log.hpp"

#include "../../hvisor_synchronization.hpp"
#include "../../cpu/hvisor_cpu_interrupt_mask_guard.hpp"

namespace ams::hvisor::platform {

    namespace {

        // The font fusee uses, one byte per row of pixels, most significant bit on the left
        #include "../../../../fusee/program/source/fusee_font.inc"
        static_assert(FontWidth == 8);

        // The panel is mounted sideways: the framebuffer has a line per column of the screen
        constexpr size_t FrameBufferWidth   = 1280;
        constexpr size_t FrameBufferStride  = 768;
        constexpr size_t ScreenHeight       = 720;

        // Each pixel of the font is drawn as a square, for the text to be readable on a photo of the screen
        constexpr size_t Scale          = 2;
        constexpr size_t CharWidth      = FontWidth * Scale;
        constexpr size_t CharHeight     = FontHeight * Scale;

        // Like fusee, leave the first column alone
        constexpr size_t FirstColumn    = 1;
        constexpr size_t NumColumns     = FrameBufferWidth / CharWidth;
        constexpr size_t NumRows        = ScreenHeight / CharHeight;
        constexpr size_t FirstLogRow    = 1;

        constexpr size_t NumStatusSlots     = MAX_CORE;
        constexpr size_t StatusSlotWidth    = (NumColumns - FirstColumn) / NumStatusSlots;

        constexpr u32 TextColor         = 0xFFFFFFFF;
        constexpr u32 BackgroundColor   = 0xFF000000;

        // Used before the BSS is cleared (to report early crashes), hence explicitly placed in .data
        #define SCREEN_LOG_DATA __attribute__((section(".data.screen_log")))
        SCREEN_LOG_DATA constinit Spinlock g_lock{};
        SCREEN_LOG_DATA constinit size_t g_column = FirstColumn;
        SCREEN_LOG_DATA constinit size_t g_row = FirstLogRow;
        SCREEN_LOG_DATA constinit bool g_started = false;
        #undef SCREEN_LOG_DATA

        ALWAYS_INLINE void SetPixel(size_t x, size_t y, u32 color)
        {
            reinterpret_cast<volatile u32 *>(ScreenLogFrameBufferAddress)[(FrameBufferWidth - x) * FrameBufferStride + y] = color;
        }

        void DrawCharacter(size_t column, size_t row, char c)
        {
            const u8 *glyph = FontData + static_cast<u8>(c) * FontHeight;
            const size_t x = column * CharWidth;
            const size_t y = row * CharHeight;

            for (size_t dy = 0; dy < CharHeight; dy++) {
                u8 bits = glyph[dy / Scale];
                for (size_t dx = 0; dx < CharWidth; dx++) {
                    SetPixel(x + dx, y + dy, (bits & (0x80u >> (dx / Scale))) != 0 ? TextColor : BackgroundColor);
                }
            }
        }

        void ClearRow(size_t row)
        {
            for (size_t column = FirstColumn; column < NumColumns; column++) {
                DrawCharacter(column, row, ' ');
            }
        }

        void NewLine()
        {
            g_column = FirstColumn;
            if (++g_row >= NumRows) {
                g_row = FirstLogRow;
            }

            // We wrap around instead of scrolling: the blank line shows where the log ends
            ClearRow(g_row);
            ClearRow(g_row + 1 >= NumRows ? FirstLogRow : g_row + 1);
        }

    }

    void ScreenLogShowValue(u32 row, const char *name, u64 value)
    {
        // Neither the lock nor the log's position: usable from crash handlers, whatever state the rest is in
        size_t column = FirstColumn;
        for (; *name != '\0'; name++) {
            DrawCharacter(column++, row, *name);
        }
        DrawCharacter(column++, row, ' ');
        for (int shift = 60; shift >= 0; shift -= 4) {
            const u32 digit = (value >> shift) & 0xF;
            DrawCharacter(column++, row, static_cast<char>(digit < 10 ? '0' + digit : 'A' + digit - 10));
        }
        while (column < NumColumns) {
            DrawCharacter(column++, row, ' ');
        }
    }

    void ScreenLogWrite(const char *str)
    {
        if (!g_started) {
            ScreenLogShowValue(11, "boot step", 11);
        }
        cpu::InterruptMaskGuard mg{};
        std::scoped_lock lk{g_lock};
        if (!g_started) {
            ScreenLogShowValue(11, "boot step", 12);
        }

        if (!g_started) {
            // Whatever was on the screen (the bootloader's logo) stays below what we write
            g_started = true;
            ClearRow(0);
            ClearRow(g_row);
        }

        for (; *str != '\0'; str++) {
            switch (*str) {
                case '\r':
                    break;
                case '\n':
                    NewLine();
                    break;
                case '\t':
                    g_column = std::min((g_column + 8) & ~size_t{7}, NumColumns - 1);
                    break;
                default:
                    if (g_column >= NumColumns) {
                        NewLine();
                    }
                    DrawCharacter(g_column++, g_row, *str);
                    break;
            }
        }
    }

    void ScreenLogSetStatus(u32 slot, const char *str)
    {
        if (slot >= NumStatusSlots) {
            return;
        }

        cpu::InterruptMaskGuard mg{};
        std::scoped_lock lk{g_lock};

        const size_t firstColumn = FirstColumn + slot * StatusSlotWidth;
        for (size_t i = 0; i < StatusSlotWidth; i++) {
            char c = *str != '\0' ? *str++ : ' ';
            DrawCharacter(firstColumn + i, 0, c);
        }
    }

}

#endif
