/*
 * Copyright (c) 2019-2020 Atmosphère-NX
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

    class MemoryMap final {
        NON_COPYABLE(MemoryMap);
        NON_MOVEABLE(MemoryMap);
        private:
            // Maps to AttrIndx[2:0]
            enum MemType {
                Memtype_Device_nGnRnE           = 0,
                Memtype_Normal                  = 1,
                Memtype_Device_nGnRE            = 2,
                Memtype_Normal_Uncacheable      = 3,
                Memtype_Guest_Slot0             = 4,
                Memtype_Guest_Slot1             = 5,
            };

            struct LoadImageLayout {
                uintptr_t startPa;
                size_t imageSize; // "image" includes "real" BSS but not tempbss

                uintptr_t tempPa;
                size_t maxTempSize;
                size_t tempSize;

                uintptr_t vbar;
            };
            static_assert(std::is_standard_layout_v<LoadImageLayout>);
            static_assert(std::is_trivial_v<LoadImageLayout>);
        private:
            // start.s
            static LoadImageLayout imageLayout;

            static uintptr_t currentPlatformMmioPage;

        public:
            static constexpr u32 addressSpaceSize = 39;

            // The following come from the fact we're using a recursive page table:
            static constexpr uintptr_t selfL2VaRange        = 0x7FC0000000ul;   // = 511 << 30
            static constexpr uintptr_t selfL3VaRange        = 0x7FFFE00000ul;   // = 511 << 30 | 511 << 21
            static constexpr uintptr_t ttblVa               = 0x7FFFFFF000ul;   // = 511 << 30 | 511 << 21 | 511 << 12
            static constexpr uintptr_t maxVa                = 0x7FFFFFFFFFul;   // = all 39 bits set

            static constexpr size_t crashStacksSize         = 0x1000ul;

            // Do not use the first 0x10000 to allow for L1/L2 mappings... The image (tempbss included) gets
            // 0x70000 (see the linker script), then come the crash stacks, etc.
            static constexpr uintptr_t imageVa              = selfL3VaRange + 0x10000;
            static constexpr uintptr_t crashStacksBottomVa  = selfL3VaRange + 0x80000;
            static constexpr uintptr_t crashStacksTopVa     = crashStacksBottomVa + crashStacksSize;
            static constexpr uintptr_t guestMemVa           = selfL3VaRange + 0x90000;
            static constexpr uintptr_t stacksBottomVa       = selfL3VaRange + 0xA0000;

            static constexpr uintptr_t mmioBaseVa           = selfL3VaRange + 0xC0000;
            static constexpr uintptr_t gicdVa               = mmioBaseVa + 0x0000;
            static constexpr uintptr_t giccVa               = mmioBaseVa + 0x1000;
            static constexpr uintptr_t gichVa               = mmioBaseVa + 0x3000;

            static constexpr uintptr_t mmioPlatBaseVa       = selfL3VaRange + 0xD0000;
            static_assert(crashStacksBottomVa - imageVa == 0x70000);

            static uintptr_t GetStartPa() { return imageLayout.startPa; }

            /*
                The three functions below are called from start.s:
                    - SetupMmu is called before the MMU is enabled, with a temporary stack.
                    - EnableMmu must not use the stack at all. Enabling the MMU makes the very next
                      instruction fetch abort (we're running from physical addresses), and the
                      exception handler then jumps to the address start.s has put in x18.
                      Therefore, nothing can be done after the MMU is enabled, and this never returns.
                    - GetBootStacks is called right after, still without a stack.
            */
            static void SetupMmu(const LoadImageLayout *layout);
            static void EnableMmu(const LoadImageLayout *layout);

            // Returns {stack top, crash stack top}.
            static std::array<uintptr_t, 2> GetBootStacks(u32 coreId);

            static constexpr uintptr_t GetStackTopVa(u32 coreId)
            {
                return stacksBottomVa + 0x2000 * coreId + 0x1000;
            }

            // Caller is expected to invalidate TLB + barrier at some point
            static uintptr_t MapPlatformMmio(uintptr_t pa, size_t size);
            // The translation table is created anew every time the boot core boots: forget what was mapped.
            static void ResetPlatformMmio()                 { currentPlatformMmioPage = mmioPlatBaseVa; }

            // Guest memory, a page at a time, in one of the current core's slots (two pages can be mapped at once).
            // Caller is expected to disable interrupts, etc, etc.
            static constexpr u32 NumGuestPageSlots = 2;
            static_assert(guestMemVa + 0x1000 * (NumGuestPageSlots + 1) * MAX_CORE <= stacksBottomVa);
            static uintptr_t MapGuestPage(uintptr_t pa, u64 memAttribs, u64 shareability, u32 slot = 0);
            static void UnmapGuestPage(u32 slot = 0);

            // Identity-maps (resp. unmaps) the 1GB block containing pa as uncacheable memory (normal write-back if
            // cacheable: the attributes everyone else uses for DRAM), TLB maintenance included.
            static void MapIdentityBlock(uintptr_t pa, bool cacheable = false);
            static void UnmapIdentityBlock(uintptr_t pa);

            // The same, the 1GB block containing pa at va instead (1GB-aligned, below the recursive mapping): a second
            // view of memory already identity-mapped with other attributes, for the CPU only.
            static void MapAliasBlock(uintptr_t va, uintptr_t pa, bool cacheable);
            static void UnmapAliasBlock(uintptr_t va);

        public:
            constexpr MemoryMap() = delete;
    };

}
