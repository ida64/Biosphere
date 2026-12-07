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

#include <mutex>

#include "hvisor_guest_display.hpp"
#include "hvisor_guest_mailbox.hpp"
#include "hvisor_guest_pause.hpp"
#include "hvisor_guest.hpp"
#include "hvisor_memory_map.hpp"
#include "cpu/hvisor_cpu_caches.hpp"
#include "hvisor_synchronization.hpp"
#include "platform/hvisor_platform.hpp"

namespace ams::hvisor {

#if MAX_GUEST > 1
    namespace {

        constexpr size_t PageSize = 0x1000;
        constexpr size_t MaxEventsPerCall = 6;
        constexpr u32 MaxPagesPerCall = 6;

        // Normal memory, write-back, inner shareable: how the guests map their RAM
        constexpr u64 NormalWriteBack = 0xFF;
        constexpr u64 InnerShareable = 3;

        struct Display {
            Spinlock lock{};
            uintptr_t ipa = 0;
            size_t size = 0;
            u32 widthHeight = 0;
            u32 stride = 0;
            u64 frames = 0;
        };

        class EventQueue final {
            NON_COPYABLE(EventQueue);
            NON_MOVEABLE(EventQueue);
            private:
                static constexpr size_t Capacity = 64;

                Spinlock m_lock{};
                u64 m_read = 0;
                u64 m_write = 0;
                u32 m_events[Capacity]{};

            public:
                constexpr EventQueue() = default;

                void Push(const u64 *events, size_t count)
                {
                    std::scoped_lock lk{m_lock};
                    for (size_t i = 0; i < count && m_write - m_read < Capacity; i++) {
                        m_events[m_write++ % Capacity] = static_cast<u32>(events[i]);
                    }
                }

                size_t Pop(u64 *events, size_t max)
                {
                    std::scoped_lock lk{m_lock};
                    size_t count = 0;
                    for (; count < max && m_read != m_write; count++) {
                        events[count] = m_events[m_read++ % Capacity];
                    }
                    return count;
                }
        };

        // Kept across deep sleep, as the guests are
        Display g_display{};
        EventQueue g_keyboard{};

        // The panel's image, as of the pause we drew on it last (under g_display.lock)
        Screen g_screen{};
        u64 g_screenPause = 0;
        bool g_screenCaptured = false;

        // Some physical memory, one page at a time, through one of the current core's slots
        class PageWindow final {
            NON_COPYABLE(PageWindow);
            NON_MOVEABLE(PageWindow);
            private:
                static constexpr uintptr_t None = ~0ul;
                u32 m_slot;
                bool m_clean;
                uintptr_t m_page = None;
                u8 *m_va = nullptr;

            public:
                // clean: write what we wrote back to memory, for whoever reads it without the CPU caches
                constexpr PageWindow(u32 slot, bool clean) : m_slot{slot}, m_clean{clean} {}
                ~PageWindow() { Release(); }

                u8 *Get(uintptr_t page)
                {
                    if (page != m_page) {
                        Release();
                        m_va = reinterpret_cast<u8 *>(MemoryMap::MapGuestPage(page, NormalWriteBack, InnerShareable, m_slot));
                        m_page = page;
                    }
                    return m_va;
                }

                void Release()
                {
                    if (m_page != None) {
                        if (m_clean) {
                            cpu::CleanInvalidateDataCacheRange(m_va, PageSize);
                        }
                        MemoryMap::UnmapGuestPage(m_slot);
                        m_page = None;
                    }
                }
        };

        // The frame buffer, as big as it fits on the screen (whole times), centered. Black around it, if whole.
        bool DrawOnScreen(const Screen &screen, bool whole)
        {
            const u32 width = g_display.widthHeight & 0xFFFF;
            const u32 height = g_display.widthHeight >> 16;
            const auto source = Guest::Get(1).TranslateRamAddress(g_display.ipa, g_display.size);
            if (!source || width == 0 || height == 0 || width > screen.width || height > screen.height) {
                return false;
            }

            const u32 scale = std::min(screen.width / width, screen.height / height);
            const u32 left = (screen.width - width * scale) / 2;
            const u32 top = (screen.height - height * scale) / 2;
            const u32 right = left + width * scale;
            const u32 bottom = top + height * scale;
            const u32 x0 = whole ? 0 : left, x1 = whole ? screen.width : right;
            const u32 y0 = whole ? 0 : top, y1 = whole ? screen.height : bottom;

            PageWindow src{0, false}, dst{1, true};
            size_t dstPageOffset = ~0ul;
            uintptr_t dstPage = 0;

            // In tiles of a GOB's width (64 bytes) by 64 lines: one page each, when block linear with blocks of 8
            // GOBs or more
            const u32 bytesPerPixel = screen.GetBytesPerPixel();
            const u32 tileWidth = 64 / bytesPerPixel;
            const u32 black = screen.FromRgb(0);
            for (u32 tileY = y0 & ~63u; tileY < y1; tileY += 64) {
                for (u32 tileX = x0 - x0 % tileWidth; tileX < x1; tileX += tileWidth) {
                    for (u32 y = std::max(tileY, y0); y < std::min(tileY + 64, y1); y++) {
                        const bool lineInside = y >= top && y < bottom;
                        const size_t sourceLine = lineInside ? static_cast<size_t>((y - top) / scale) * g_display.stride : 0;
                        for (u32 x = std::max(tileX, x0); x < std::min(tileX + tileWidth, x1); x++) {
                            u32 pixel = black;
                            if (lineInside && x >= left && x < right) {
                                const size_t offset = sourceLine + 4 * ((x - left) / scale);
                                const u32 xrgb = *reinterpret_cast<const u32 *>(src.Get(*source + (offset & ~(PageSize - 1))) + (offset & (PageSize - 1)));
                                pixel = screen.FromRgb(xrgb & 0xFFFFFF);
                            }

                            const size_t offset = screen.GetOffset(x, y);
                            if ((offset & ~(PageSize - 1)) != dstPageOffset) {
                                const auto page = platform::GetScreenPage(offset);
                                if (!page) {
                                    return false;
                                }
                                dstPageOffset = offset & ~(PageSize - 1);
                                dstPage = *page;
                            }
                            u8 *target = dst.Get(dstPage) + (offset & (PageSize - 1));
                            if (bytesPerPixel == 2) {
                                *reinterpret_cast<u16 *>(target) = static_cast<u16>(pixel);
                            } else {
                                *reinterpret_cast<u32 *>(target) = pixel;
                            }
                        }
                    }
                }
            }
            return true;
        }

        // While the primary guest is paused, the frame buffer goes on the screen it left (on the first frame
        // after it paused, we look where that is)
        void ShowOnScreen()
        {
            const u64 pause = GuestPause::GetPauseNumber();
            if (pause == 0 || g_display.size == 0) {
                return;
            }

            const bool first = pause != g_screenPause;
            if (first) {
                g_screenPause = pause;
                g_screenCaptured = platform::CaptureScreen(g_screen);
            }
            if (g_screenCaptured && DrawOnScreen(g_screen, first)) {
                GuestPause::CountFrameOnScreen();
            }
        }

        GuestMailbox::Result DisplaySet(Guest &caller, uintptr_t ipa, size_t size, u32 widthHeight, u32 stride)
        {
            const u32 height = widthHeight >> 16;
            if ((ipa & (PageSize - 1)) != 0 || !caller.TranslateRamAddress(ipa, size) || static_cast<u64>(stride) * height > size) {
                return GuestMailbox::Result_InvalidArgument;
            }

            std::scoped_lock lk{g_display.lock};
            g_display.ipa = ipa;
            g_display.size = size;
            g_display.widthHeight = widthHeight;
            g_display.stride = stride;
            g_display.frames = 0;
            return GuestMailbox::Result_Success;
        }

        // Copies the frame buffer page at offset to the caller's page at dstIpa. False if either isn't there.
        bool CopyPage(Guest &caller, size_t offset, uintptr_t dstIpa)
        {
            const auto src = Guest::Get(1).TranslateRamAddress(g_display.ipa + offset, PageSize);
            const auto dst = caller.TranslateRamAddress(dstIpa, PageSize);
            if (!src || !dst || (dstIpa & (PageSize - 1)) != 0) {
                return false;
            }

            const uintptr_t srcVa = MemoryMap::MapGuestPage(*src, NormalWriteBack, InnerShareable, 0);
            const uintptr_t dstVa = MemoryMap::MapGuestPage(*dst, NormalWriteBack, InnerShareable, 1);
            std::memcpy(reinterpret_cast<void *>(dstVa), reinterpret_cast<const void *>(srcVa), std::min(PageSize, g_display.size - offset));
            MemoryMap::UnmapGuestPage(1);
            MemoryMap::UnmapGuestPage(0);
            return true;
        }

    }

    void GuestDisplay::HandleCall(ExceptionStackFrame *frame, Guest &caller, u32 functionId)
    {
        if (!platform::AreSecondaryGuestsPresent() || caller.GetId() > 1) {
            frame->WriteRegister(0, GuestMailbox::Result_NotPresent);
            return;
        }

        // Who may call what
        const bool fromPrimary = functionId == DisplayInfoFunctionId || functionId == DisplayReadFunctionId || functionId == InputSendFunctionId;
        if (fromPrimary != caller.IsPrimary()) {
            frame->WriteRegister(0, GuestMailbox::Result_InvalidArgument);
            return;
        }

        GuestMailbox::Result result = GuestMailbox::Result_Success;
        switch (functionId) {
            case DisplaySetFunctionId:
                result = DisplaySet(
                    caller, frame->ReadRegister(1), frame->ReadRegister(2), frame->ReadRegister<u32>(3), frame->ReadRegister<u32>(4)
                );
                break;

            case DisplayPresentFunctionId: {
                std::scoped_lock lk{g_display.lock};
                g_display.frames++;
                ShowOnScreen();
                break;
            }

            case DisplayInfoFunctionId: {
                std::scoped_lock lk{g_display.lock};
                frame->WriteRegister(1, g_display.widthHeight);
                frame->WriteRegister(2, g_display.stride);
                frame->WriteRegister(3, g_display.size);
                frame->WriteRegister(4, g_display.frames);
                break;
            }

            case DisplayReadFunctionId: {
                std::scoped_lock lk{g_display.lock};
                const size_t offset = frame->ReadRegister(1);
                if (g_display.size == 0 || (offset & (PageSize - 1)) != 0) {
                    result = GuestMailbox::Result_InvalidArgument;
                    break;
                }

                u64 copied = 0;
                for (u32 i = 0; i < MaxPagesPerCall; i++) {
                    const uintptr_t dst = frame->ReadRegister(2 + i);
                    const size_t pageOffset = offset + i * PageSize;
                    if (dst == 0 || pageOffset >= g_display.size) {
                        continue;
                    }
                    if (!CopyPage(caller, pageOffset, dst)) {
                        result = GuestMailbox::Result_InvalidArgument;
                        break;
                    }
                    copied++;
                }
                frame->WriteRegister(1, copied);
                break;
            }

            case InputSendFunctionId: {
                u64 events[MaxEventsPerCall];
                const size_t count = std::min<size_t>(frame->ReadRegister(1), MaxEventsPerCall);
                for (size_t i = 0; i < count; i++) {
                    events[i] = frame->ReadRegister(2 + i);
                }
                g_keyboard.Push(events, count);
                break;
            }

            case InputReceiveFunctionId: {
                u64 events[MaxEventsPerCall];
                const size_t count = g_keyboard.Pop(events, MaxEventsPerCall);
                frame->WriteRegister(1, count);
                for (size_t i = 0; i < MaxEventsPerCall; i++) {
                    frame->WriteRegister(2 + i, i < count ? events[i] : 0);
                }
                break;
            }

            default:
                result = GuestMailbox::Result_InvalidArgument;
                break;
        }

        frame->WriteRegister(0, result);
    }
#else
    void GuestDisplay::HandleCall(ExceptionStackFrame *frame, Guest &, u32)
    {
        frame->WriteRegister(0, GuestMailbox::Result_NotPresent);
    }
#endif

}
