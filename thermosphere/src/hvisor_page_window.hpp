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
#include "hvisor_memory_map.hpp"
#include "cpu/hvisor_cpu_caches.hpp"

namespace ams::hvisor {

    // Normal memory, write-back, inner shareable: how the guests map their RAM
    constexpr inline u64 GuestNormalWriteBack = 0xFF;
    constexpr inline u64 GuestInnerShareable = 3;

    // Some physical memory, one page at a time, through one of the current core's slots
    class PageWindow final {
        NON_COPYABLE(PageWindow);
        NON_MOVEABLE(PageWindow);
        private:
            static constexpr size_t PageSize = 0x1000;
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
                    m_va = reinterpret_cast<u8 *>(MemoryMap::MapGuestPage(page, GuestNormalWriteBack, GuestInnerShareable, m_slot));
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

}
