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

#include "hvisor_stage2.hpp"
#include "hvisor_guest.hpp"

#include "cpu/hvisor_cpu_instructions.hpp"
#include "cpu/hvisor_cpu_sysreg_general.hpp"
#include "platform/hvisor_platform.hpp"

namespace ams::hvisor {

    void EnableStage2()
    {
        using namespace cpu;

        // Every core starts by running the primary guest
        uintptr_t vttbr = Guest::GetPrimary().GetVttbr();

        u32 ps = THERMOSPHERE_GET_SYSREG(id_aa64mmfr0_el1) & 0xF;
        /*
            - PA size: from ID_AA64MMFR0_EL1
            - Granule size: 4KB
            - Shareability attribute for memory associated with translation table walks using VTTBR_EL2:
                Inner Shareable
            - Outer cacheability attribute for memory associated with translation table walks using VTTBR_EL2:
                Normal memory, Outer Write-Back Read-Allocate Write-Allocate Cacheable
            - Inner cacheability attribute for memory associated with translation table walks using VTTBR_EL2:
                Normal memory, Inner Write-Back Read-Allocate Write-Allocate Cacheable
            - SL0 = start at level 1
            - T0SZ = from the platform
        */
        u64 vtcr = VTCR_EL2_RSVD | TCR_PS(ps) | TCR_TG0(TranslationGranule_4K) | TCR_SHARED_INNER | TCR_ORGN_WBWA | TCR_IRGN_WBWA | VTCR_SL0(1) | TCR_T0SZ(platform::Stage2AddressSpaceSize);

        // Stage 2 regs config
        THERMOSPHERE_SET_SYSREG(vttbr_el2, vttbr);
        THERMOSPHERE_SET_SYSREG(vtcr_el2, vtcr);
        dsb();
        isb();

        // Enable stage 2
        u64 hcr = THERMOSPHERE_GET_SYSREG(hcr_el2);
        hcr |= HCR_VM;
        THERMOSPHERE_SET_SYSREG(hcr_el2, hcr);
        dsb();
        isb();

        // TLB invalidation
        TlbInvalidateEl1Stage12Local();
        dsb();
        isb();
    }

}
