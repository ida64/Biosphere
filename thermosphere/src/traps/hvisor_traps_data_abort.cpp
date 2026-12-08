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

#include "hvisor_traps_data_abort.hpp"

#include "../hvisor_core_context.hpp"
#include "../hvisor_guest.hpp"
#include "../cpu/hvisor_cpu_sysreg_general.hpp"
#include "../cpu/hvisor_cpu_instructions.hpp"

// Lower el

namespace ams::hvisor::traps {

    void DumpUnhandledDataAbort(cpu::DataAbortIss dabtIss, u64 far, const char *msg)
    {
        char s1[64], s2[32], s3[64] = "";
        static_cast<void>(s1);
        static_cast<void>(s2);
        static_cast<void>(s3);
        sprintf(s1, "Unhandled%s %s", msg , dabtIss.wnr ? "write" : "read");
        if (dabtIss.fnv) {
            sprintf(s2, "<unk>");
        } else {
            sprintf(s2, "%016lx", far);
        }

        if (dabtIss.isv) {
            sprintf(s3, ", size %u Rt=%u", BIT(dabtIss.sas), dabtIss.srt);
        }

        DEBUG("%s at %s%s\n", s1, s2, s3);
    }

    namespace {

        // The faulting IPA. HPFAR_EL2 has it for stage 2 translation and access flag faults only (UNKNOWN for
        // permission ones, as on our read only and no access device pages): for those, the guest's stage 1 translates
        // its FAR again (as KVM does), as seen from the EL it was at; its PAR_EL1 left as it was. Interrupts are masked.
        std::optional<u64> GetFaultingIpaPage(const ExceptionStackFrame *frame, cpu::DataAbortIss dabtIss)
        {
            constexpr u32 PermissionFaultMask = 0x3C, PermissionFault = 0x0C;
            if ((dabtIss.dfsc & PermissionFaultMask) != PermissionFault || dabtIss.s1ptw) {
                return (THERMOSPHERE_GET_SYSREG(hpfar_el2) & MASK2L(43, 4)) << 8;
            }
            const bool el0 = frame->IsA32() ? (frame->spsr_el2 & 0xF) == 0 : (frame->spsr_el2 & 0xC) == 0;
            const u64 guestPar = THERMOSPHERE_GET_SYSREG(par_el1);
            if (el0) {
                __asm__ __volatile__ ("at s1e0r, %0" :: "r"(frame->far_el2) : "memory");
            } else {
                __asm__ __volatile__ ("at s1e1r, %0" :: "r"(frame->far_el2) : "memory");
            }
            cpu::isb();
            const u64 par = THERMOSPHERE_GET_SYSREG(par_el1);
            THERMOSPHERE_SET_SYSREG(par_el1, guestPar);
            if ((par & cpu::PAR_F) != 0) {
                return std::nullopt;
            }
            return par & MASK2L(47, 12);
        }

    }

    void HandleLowerElDataAbort(ExceptionStackFrame *frame, cpu::ExceptionSyndromeRegister esr)
    {
        cpu::DataAbortIss dabtIss;
        u32 iss = esr.iss;
        std::memcpy(&dabtIss, &iss, 4);

        // far_el2 is the guest *virtual* address. What we want to compare with our stage 2 holes is the
        // intermediate physical address (see GetFaultingIpaPage)
        u64 far = frame->far_el2;
        const std::optional<u64> farPage = GetFaultingIpaPage(frame, dabtIss);
        u64 farpg = farPage.value_or(0);
        size_t off = far & 0xFFF;
        size_t sz = dabtIss.GetAccessSize();

        const u64 ipa = farpg | off;
        Guest &guest = currentCoreCtx->GetCurrentVCpu()->GetGuest();

        if (!dabtIss.HasValidFar() || sz > 4 || !farPage.has_value()) {
            // Not something we can emulate (we don't support 8-byte accesses for MMIO either)
            DumpUnhandledDataAbort(dabtIss, far, "");
        } else if (farpg == VirtualGic::gicdPhysicalAddress) {
            VirtualGic &vgic = guest.GetVirtualGic();
            if (VirtualGic::ValidateGicdRegisterAccess(off, sz)) {
                if (dabtIss.wnr) {
                    // Register write
                    u32 reg = frame->ReadRegister<u32>(dabtIss.srt);
                    vgic.WriteGicdRegister(reg, off, sz);
                } else {
                    // Register read
                    frame->WriteRegister(dabtIss.srt, vgic.ReadGicdRegister(off, sz));
                }
            } else {
                // Invalid GICD access
                DumpUnhandledDataAbort(dabtIss, far, "GICD");
            }
        } else if (dabtIss.wnr) {
            // The guest's other emulated devices. Without a device: write ignored.
            if (!guest.WriteDeviceRegister(ipa, sz, frame->ReadRegister<u32>(dabtIss.srt))) {
                DumpUnhandledDataAbort(dabtIss, far, "");
            }
        } else {
            // Without a device: read as zero.
            u32 value = 0;
            if (!guest.ReadDeviceRegister(ipa, sz, &value)) {
                DumpUnhandledDataAbort(dabtIss, far, "");
            }
            frame->WriteRegister(dabtIss.srt, value);
        }

        // Skip instruction anyway
        frame->SkipInstruction(esr.il == 0 ? 2 : 4);
    }

}
