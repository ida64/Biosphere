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

#include "hvisor_guest_menu.hpp"

#if defined(PLATFORM_TEGRA_T210_NINTENDO) && THERMOSPHERE_SD_SELFTEST

#include <algorithm>
#include <array>
#include <cstring>

#include <vapours/util/util_scope_guard.hpp>

#include "hvisor_generic_timer.hpp"
#include "hvisor_guest_pause.hpp"
#include "hvisor_page_window.hpp"
#include "hvisor_screen.hpp"
#include "platform/hvisor_platform.hpp"

namespace ams::hvisor {

    namespace {

        // The glyphs we write, from the font fusee uses (8x16, a byte per row, most significant bit on the left)
        #include "../../fusee/program/source/fusee_font.inc"
        constexpr char GlyphChars[] = "emuMCsySDNA";
        constexpr size_t NumGlyphs = sizeof(GlyphChars) - 1;
        constexpr auto Glyphs = [] {
            std::array<u8, NumGlyphs * FontHeight> glyphs{};
            for (size_t i = 0; i < NumGlyphs; i++) {
                for (size_t row = 0; row < FontHeight; row++) {
                    glyphs[i * FontHeight + row] = FontData[static_cast<u8>(GlyphChars[i]) * FontHeight + row];
                }
            }
            return glyphs;
        }();

        /*
            The layout, in design units: the panel's size as it looks on 720 lines (the handheld screen), scaled to the
            screen's height. Everything in 1/16 pixels from there on, relative to the part of the screen we draw on: the
            panel and its shadow's margin around it.
        */
        constexpr s32 PanelWidth = 408, PanelHeight = 216, PanelRadius = 30, Margin = 28;
        constexpr s32 Padding = 24, TileSize = 168, TileGap = 24, TileRadius = 24;
        constexpr s32 IconSize = 96, IconTop = 16, LabelTop = 126;

        struct Rect {
            s32 left, top, right, bottom;
        };

        struct Layout {
            u32 x0, y0, width, height;      // on the screen, in pixels
            s32 unit;                       // 1/16 pixels per design unit
            Rect panel;
            Rect tiles[2];

            constexpr s32 D(s32 designUnits) const { return designUnits * unit; }
        };

        // A part of ours (pixels, from our top left corner)
        struct Area {
            u32 x, y, width, height;
        };

        // The pixels of the screen in that area, in tiles of a GOB's width by 64 lines (one page each, when block
        // linear with blocks of 8 GOBs or more), for f(x, y, where it is) (ours)
        template<typename F>
        bool ForEachPixel(const Screen &screen, const Layout &l, const Area &area, F f)
        {
            PageWindow window{0, true};
            const u32 tileWidth = 64 / screen.GetBytesPerPixel();
            const u32 x0 = l.x0 + area.x, y0 = l.y0 + area.y, x1 = x0 + area.width, y1 = y0 + area.height;
            for (u32 tileY = y0 & ~63u; tileY < y1; tileY += 64) {
                for (u32 tileX = x0 - x0 % tileWidth; tileX < x1; tileX += tileWidth) {
                    for (u32 y = std::max(tileY, y0); y < std::min(tileY + 64, y1); y++) {
                        for (u32 x = std::max(tileX, x0); x < std::min(tileX + tileWidth, x1); x++) {
                            const size_t offset = screen.GetOffset(x, y);
                            const auto page = platform::GetScreenPage(offset);
                            if (!page) {
                                return false;
                            }
                            f(x - l.x0, y - l.y0, window.Get(*page) + (offset & 0xFFF));
                        }
                    }
                }
            }
            return true;
        }

        u64 Sqrt(u64 v)
        {
            if (v == 0) {
                return 0;
            }
            u64 x = 1ul << ((64 - __builtin_clzl(v) + 1) / 2), y = (x + v / x) / 2;
            while (y < x) {
                x = y;
                y = (x + v / x) / 2;
            }
            return x;
        }

        // Signed distance from (px, py) to the rounded rectangle, negative inside (1/16 pixels)
        s32 Distance(s32 px, s32 py, const Rect &r, s32 radius)
        {
            const s32 qx = std::abs(2 * px - r.left - r.right) / 2 - ((r.right - r.left) / 2 - radius);
            const s32 qy = std::abs(2 * py - r.top - r.bottom) / 2 - ((r.bottom - r.top) / 2 - radius);
            const s64 ox = std::max(qx, 0), oy = std::max(qy, 0);
            return static_cast<s32>(Sqrt(ox * ox + oy * oy)) + std::min(std::max(qx, qy), 0) - radius;
        }

        // How much of a pixel (out of 256) lies inside, at that distance from its center
        u32 Coverage(s32 distance)
        {
            return static_cast<u32>(std::clamp(128 - distance * 16, 0, 256));
        }

        // A stroke of that width along the inside of the edge
        u32 RimCoverage(s32 distance, s32 width)
        {
            return Coverage(distance) * (256 - Coverage(distance + width)) / 256;
        }

        // a to b by t (out of 256), each of 0xRRGGBB
        u32 Mix(u32 a, u32 b, u32 t)
        {
            u32 out = 0;
            for (u32 shift = 0; shift < 24; shift += 8) {
                out |= (((a >> shift & 0xFF) * (256 - t) + (b >> shift & 0xFF) * t) >> 8) << shift;
            }
            return out;
        }

        constexpr u32 White = 0xFFFFFF;

        // One pass of a box blur along a line (count pixels, step apart), its ends repeated
        void BlurLine(const u32 *src, u32 *dst, s32 count, s32 step, s32 radius)
        {
            const u32 inverse = (1u << 16) / (2 * radius + 1);
            const auto at = [&](s32 i) { return src[std::clamp(i, 0, count - 1) * step]; };
            u32 r = 0, g = 0, b = 0;
            for (s32 i = -radius; i <= radius; i++) {
                r += at(i) >> 16 & 0xFF;
                g += at(i) >> 8 & 0xFF;
                b += at(i) & 0xFF;
            }
            for (s32 i = 0; i < count; i++) {
                dst[i * step] = (r * inverse >> 16) << 16 | (g * inverse >> 16) << 8 | (b * inverse >> 16);
                const u32 out = at(i - radius), in = at(i + radius + 1);
                r += (in >> 16 & 0xFF) - (out >> 16 & 0xFF);
                g += (in >> 8 & 0xFF) - (out >> 8 & 0xFF);
                b += (in & 0xFF) - (out & 0xFF);
            }
        }

        // Three passes each way: close enough to a gaussian
        void Blur(const u32 *src, u32 *dst, u32 *temp, s32 width, s32 height, s32 radius)
        {
            for (u32 pass = 0; pass < 3; pass++) {
                for (s32 y = 0; y < height; y++) {
                    BlurLine((pass == 0 ? src : dst) + y * width, temp + y * width, width, 1, radius);
                }
                for (s32 x = 0; x < width; x++) {
                    BlurLine(temp + x, dst + x, height, width, radius);
                }
            }
        }

        // A string's glyph pixel at (fx, fy) (font pixels from its top left corner)
        bool GlyphPixel(const char *text, s32 fx, s32 fy)
        {
            if (fx < 0 || fy < 0 || fy >= static_cast<s32>(FontHeight) || static_cast<size_t>(fx / FontWidth) >= std::strlen(text)) {
                return false;
            }
            const char *glyph = std::strchr(GlyphChars, text[fx / FontWidth]);
            return glyph != nullptr && (Glyphs[(glyph - GlyphChars) * FontHeight + fy] & (0x80u >> (fx % FontWidth))) != 0;
        }

        // How much of the pixel at (px, py) the text covers, centered on cx with its top at top (1/16 pixels, the font
        // scaled as the design units): 2x2 samples
        u32 TextCoverage(const Layout &l, const char *text, s32 px, s32 py, s32 cx, s32 top)
        {
            const s32 left = cx - static_cast<s32>(std::strlen(text) * FontWidth) * l.unit / 2;
            u32 covered = 0;
            for (s32 sy = 4; sy < 16; sy += 8) {
                for (s32 sx = 4; sx < 16; sx += 8) {
                    const s32 x = px - 8 + sx - left, y = py - 8 + sy - top;
                    covered += x >= 0 && y >= 0 && GlyphPixel(text, x / l.unit, y / l.unit) ? 64 : 0;
                }
            }
            return covered;
        }

        // The icons, in design units (IconSize square): an SD card for emuMMC, a NAND chip for sysMMC; the color of
        // the point (x, y) (1/16 design units), 0 for none (nothing is black)
        u32 IconColor(bool sdCard, s32 x, s32 y)
        {
            const auto in = [&](s32 left, s32 top, s32 right, s32 bottom, s32 radius) {
                return Distance(x, y, Rect{16 * left, 16 * top, 16 * right, 16 * bottom}, 16 * radius) < 0;
            };
            if (sdCard) {
                // Its corner cut off at the top right, a band across with "SD" on it (see Render)
                if (!in(20, 8, 76, 88, 6) || x - y > 16 * 54) {
                    return 0;
                }
                return in(20, 50, 76, 74, 0) ? 0x0A84FF : 0xF2F2F7;
            }
            if (in(24, 24, 72, 72, 5)) {
                return in(28, 28, 36, 36, 4) ? 0x8E8E93 : 0x3A3A3C;
            }
            for (s32 k = 0; k < 4; k++) {
                const s32 at = 29 + 11 * k;
                if (in(at, 12, at + 6, 24, 1) || in(at, 72, at + 6, 84, 1) || in(12, at, 24, at + 6, 1) || in(72, at, 84, at + 6, 1)) {
                    return 0xAEAEB2;
                }
            }
            return 0;
        }

        // The menu's pixel at (x, y) of our part of the screen, over what's there (original) and its blurred version
        u32 Render(const Layout &l, u32 x, u32 y, u32 original, u32 blurred, u32 selected, u32 running, u32 emummcInstance)
        {
            const s32 px = static_cast<s32>(x) * 16 + 8, py = static_cast<s32>(y) * 16 + 8;
            const s32 panelDistance = Distance(px, py, l.panel, l.D(PanelRadius));

            // Its shadow, a little below it
            const Rect shadow = {l.panel.left, l.panel.top + l.D(6), l.panel.right, l.panel.bottom + l.D(6)};
            const s32 spread = l.D(Margin - 6);
            const s32 shadowDistance = std::clamp(Distance(px, py, shadow, l.D(PanelRadius)), 0, spread);
            const u32 fade = static_cast<u32>(256 - shadowDistance * 256 / spread);
            u32 color = Mix(original, 0, 110 * fade * fade >> 16);

            const u32 panelCoverage = Coverage(panelDistance);
            if (panelCoverage == 0) {
                return color;
            }

            // Frosted glass, dark, lighter towards the top, with a light rim
            u32 glass = Mix(blurred, 0x1C1C1E, 120);
            glass = Mix(glass, White, static_cast<u32>(std::clamp(28 * (l.panel.bottom - py) / (l.panel.bottom - l.panel.top), 0, 28)));
            glass = Mix(glass, White, RimCoverage(panelDistance, l.unit * 3 / 2) * 90 >> 8);

            for (u32 i = 0; i < 2; i++) {
                const Rect &tile = l.tiles[i];
                const s32 tileDistance = Distance(px, py, tile, l.D(TileRadius));
                const bool isSelected = i == selected;
                glass = Mix(glass, White, Coverage(tileDistance) * (isSelected ? 60 : 16) >> 8);
                if (isSelected) {
                    glass = Mix(glass, White, RimCoverage(tileDistance, l.D(3)) * 230 >> 8);
                }

                // The icon, 4x4 samples
                const bool sdCard = i == 0;
                const s32 cx = (tile.left + tile.right) / 2, iconLeft = cx - l.D(IconSize) / 2, iconTop = tile.top + l.D(IconTop);
                if (px >= iconLeft - 16 && px < iconLeft + l.D(IconSize) + 16 && py >= iconTop - 16 && py < iconTop + l.D(IconSize) + 16) {
                    u32 r = 0, g = 0, b = 0, covered = 0;
                    for (s32 sy = 2; sy < 16; sy += 4) {
                        for (s32 sx = 2; sx < 16; sx += 4) {
                            const u32 c = IconColor(sdCard, (px - 8 + sx - iconLeft) * 16 / l.unit, (py - 8 + sy - iconTop) * 16 / l.unit);
                            if (c != 0) {
                                r += c >> 16 & 0xFF;
                                g += c >> 8 & 0xFF;
                                b += c & 0xFF;
                                covered++;
                            }
                        }
                    }
                    if (covered != 0) {
                        glass = Mix(glass, (r / covered) << 16 | (g / covered) << 8 | (b / covered), covered * 16);
                    }
                    // What's written on it
                    const s32 textTop = iconTop + l.D(sdCard ? 54 : 40);
                    glass = Mix(glass, White, TextCoverage(l, sdCard ? "SD" : "NAND", px, py, cx, textTop) * (sdCard ? 256 : 200) >> 8);
                }

                // Its name, and a dot under it for the one running (as the Dock has)
                const char *name = i == 0 ? "emuMMC" : "sysMMC";
                glass = Mix(glass, White, TextCoverage(l, name, px, py, cx, tile.top + l.D(LabelTop)) * (isSelected ? 256 : 170) >> 8);
                const u32 instance = i == 0 ? emummcInstance : 1 - emummcInstance;
                if (instance == running) {
                    const Rect dot = {cx - l.D(4), tile.bottom + l.D(6), cx + l.D(4), tile.bottom + l.D(14)};
                    glass = Mix(glass, White, Coverage(Distance(px, py, dot, l.D(4))) * 220 >> 8);
                }
            }
            // How much of the pixel the panel covers, on top (see WithAlpha)
            return Mix(color, glass, panelCoverage) | std::min(panelCoverage, 255u) << 24;
        }

        /*
            A pixel of ours for the screen, from Render's: Horizon's layer may be see-through (alpha, the layers under it
            showing, whatever its color there): as much as it was where the panel isn't, opaque where it is.
        */
        u32 WithAlpha(const Screen &screen, u32 rendered, u32 original)
        {
            const u32 pixel = screen.FromRgb(rendered & 0xFFFFFF);
            if (screen.GetBytesPerPixel() != 4) {
                return pixel;
            }
            const u32 alpha = original >> 24, coverage = rendered >> 24;
            return (pixel & 0xFFFFFF) | (alpha + ((255 - alpha) * coverage + 127) / 255) << 24;
        }

        u64 Now()
        {
            return static_cast<u64>(GenericTimer::GetSystemTick());
        }

    }

    bool GuestMenu::Run(u32 runningInstance, u32 emummcInstance, bool (*armSwitch)())
    {
        if (!GuestPause::StopPrimaryForHypervisor()) {
            DEBUG("EL2: guest menu: Horizon didn't stop\n");
            return false;
        }
        ON_SCOPE_EXIT { GuestPause::ReleasePrimaryFromHypervisor(); };

        Screen screen{};
        if (!platform::CaptureScreen(screen)) {
            DEBUG("EL2: guest menu: no screen to draw on\n");
            return false;
        }

        Layout l{};
        l.unit = static_cast<s32>(screen.height * 16 / 720);
        const u32 panelWidth = static_cast<u32>(l.D(PanelWidth) / 16), panelHeight = static_cast<u32>(l.D(PanelHeight) / 16);
        const u32 margin = static_cast<u32>(l.D(Margin) / 16);
        if (panelWidth + 2 * margin > screen.width || panelHeight + 2 * margin > screen.height) {
            return false;
        }
        l.width = panelWidth + 2 * margin;
        l.height = panelHeight + 2 * margin;
        l.x0 = (screen.width - l.width) / 2;
        l.y0 = (screen.height - l.height) / 2;
        l.panel = {l.D(Margin), l.D(Margin), l.D(Margin + PanelWidth), l.D(Margin + PanelHeight)};
        for (s32 i = 0; i < 2; i++) {
            const s32 left = l.panel.left + l.D(Padding + i * (TileSize + TileGap)), top = l.panel.top + l.D(Padding);
            l.tiles[i] = {left, top, left + l.D(TileSize), top + l.D(TileSize)};
        }

        // What's on the screen there, as it is (to put back) and as colors, then blurred; then the menu, with either
        // tile picked, ready to go on the screen (a change of pick only copies what differs, quickly: the screen shows
        // what we write as we write it). In our scratch memory.
        const size_t pixels = static_cast<size_t>(l.width) * l.height;
        const auto scratch = platform::MapScratchMemory();
        if (!scratch.has_value() || scratch->second < 5 * pixels * sizeof(u32)) {
            DEBUG("EL2: guest menu: no scratch memory\n");
            return false;
        }
        ON_SCOPE_EXIT { platform::UnmapScratchMemory(); };
        u32 *saved = reinterpret_cast<u32 *>(scratch->first);
        u32 *original = saved + pixels, *blurred = original + pixels, *frames[2] = {blurred + pixels, blurred + 2 * pixels};

        const u32 bytesPerPixel = screen.GetBytesPerPixel();
        const auto load = [&](const u8 *p) { return bytesPerPixel == 2 ? *reinterpret_cast<const u16 *>(p) : *reinterpret_cast<const u32 *>(p); };
        const auto store = [&](u8 *p, u32 value) {
            if (bytesPerPixel == 2) {
                *reinterpret_cast<u16 *>(p) = static_cast<u16>(value);
            } else {
                *reinterpret_cast<u32 *>(p) = value;
            }
        };
        const Area all = {0, 0, l.width, l.height};
        const u64 renderStart = Now();
        if (!ForEachPixel(screen, l, all, [&](u32 x, u32 y, u8 *p) {
            saved[y * l.width + x] = load(p);
            original[y * l.width + x] = screen.ToRgb(saved[y * l.width + x]);
        })) {
            return false;
        }
        Blur(original, blurred, frames[0], static_cast<s32>(l.width), static_cast<s32>(l.height), std::max(l.D(14) / 16, 1));
        // The second frame first: the first one's buffer held the blur's passes
        for (u32 pick = 2; pick-- > 0;) {
            for (u32 y = 0; y < l.height; y++) {
                for (u32 x = 0; x < l.width; x++) {
                    const size_t i = y * l.width + x;
                    frames[pick][i] = WithAlpha(screen, Render(l, x, y, original[i], blurred[i], pick, runningInstance, emummcInstance), saved[i]);
                }
            }
        }

        // The tiles, their rings and the dot under them: all that differs between the two
        const u32 tilesLeft = static_cast<u32>(l.tiles[0].left / 16) - 2, tilesTop = static_cast<u32>(l.tiles[0].top / 16) - 2;
        const Area tiles = {
            tilesLeft, tilesTop, static_cast<u32>(l.tiles[1].right / 16) + 3 - tilesLeft, static_cast<u32>(l.tiles[1].bottom / 16) + 3 - tilesTop,
        };
        const auto show = [&](u32 pick, const Area &area) {
            ForEachPixel(screen, l, area, [&](u32 x, u32 y, u8 *p) { store(p, frames[pick][y * l.width + x]); });
        };

        // The other instance picked to start with: the power button once more switches
        const u32 emummcTile = 0;
        u32 selected = (1 - runningInstance) == emummcInstance ? emummcTile : 1 - emummcTile;
        show(selected, all);
        DEBUG(
            "EL2: guest menu: up in %lu ms (%ux%u screen), instance %u running\n",
            (Now() - renderStart) * 1000 / THERMOSPHERE_GET_SYSREG(cntfrq_el0), screen.width, screen.height, runningInstance
        );

        // The buttons held to bring it up count once let go
        const u64 frequency = THERMOSPHERE_GET_SYSREG(cntfrq_el0);
        const u64 start = Now();
        u32 previous = platform::ReadMenuButtons();
        std::optional<u32> chosen;
        while (!chosen.has_value() && Now() - start < MenuTimeoutSeconds * frequency) {
            for (const u64 until = Now() + frequency / 60; Now() < until;) {
            }
            const u32 buttons = platform::ReadMenuButtons();
            const u32 pressed = buttons & ~previous;
            previous = buttons;
            if ((pressed & platform::MenuButton_Power) != 0) {
                chosen = selected == emummcTile ? emummcInstance : 1 - emummcInstance;
            } else if ((pressed & (platform::MenuButton_VolumeDown | platform::MenuButton_VolumeUp)) != 0) {
                const u32 next = (pressed & platform::MenuButton_VolumeDown) != 0 ? 0 : 1;
                if (next != selected) {
                    selected = next;
                    show(selected, tiles);
                }
            }
        }

        // Everything let go before Horizon runs again, the picture as it was
        for (const u64 deadline = Now() + 2 * frequency; platform::ReadMenuButtons() != 0 && Now() < deadline;) {
        }

        // The other instance chosen and the switch armed: dark at once (Horizon's sleep takes its time), before its
        // picture comes back
        const bool switching = chosen.has_value() && *chosen != runningInstance && armSwitch();
        if (switching) {
            platform::TurnBacklightOff();
        }
        ForEachPixel(screen, l, all, [&](u32 x, u32 y, u8 *p) { store(p, saved[y * l.width + x]); });
        DEBUG("EL2: guest menu: %s\n", switching ? "switches" : chosen.has_value() ? "stays" : "closed");
        return switching;
    }

}

#endif
