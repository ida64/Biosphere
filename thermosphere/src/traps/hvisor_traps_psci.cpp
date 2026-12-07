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

#include "hvisor_traps_psci.hpp"
#include "hvisor_traps_wfx.hpp"

#include "../hvisor_core_context.hpp"
#include "../hvisor_guest.hpp"
#include "../hvisor_guest_mailbox.hpp"
#include "../hvisor_guest_display.hpp"
#include "../hvisor_guest_pause.hpp"

namespace ams::hvisor::traps {

    namespace {

        // Arm DEN 0022: function identifiers. The SMC64 variants only differ by bit 30.
        enum PsciFunction : u32 {
            PsciFunction_Version            = 0x84000000,
            PsciFunction_CpuSuspend         = 0x84000001,
            PsciFunction_CpuOff             = 0x84000002,
            PsciFunction_CpuOn              = 0x84000003,
            PsciFunction_AffinityInfo       = 0x84000004,
            PsciFunction_MigrateInfoType    = 0x84000006,
            PsciFunction_SystemOff          = 0x84000008,
            PsciFunction_SystemReset        = 0x84000009,
            PsciFunction_Features           = 0x8400000A,
        };

        constexpr u32 Smc64Bit = BIT(30);

        enum PsciResult : s64 {
            PsciResult_Success              = 0,
            PsciResult_NotSupported         = -1,
            PsciResult_InvalidParameters    = -2,
            PsciResult_AlreadyOn            = -4,
        };

        constexpr s64 PsciVersion_1_0 = 0x00010000;

        // AFFINITY_INFO results
        constexpr s64 AffinityInfo_On   = 0;
        constexpr s64 AffinityInfo_Off  = 1;

        // MIGRATE_INFO_TYPE: no trusted OS, no migration needed
        constexpr s64 MigrateInfoType_NotPresent = 2;

        constexpr bool IsImplemented(u32 function)
        {
            switch (function) {
                case PsciFunction_Version:
                case PsciFunction_CpuSuspend:
                case PsciFunction_CpuSuspend | Smc64Bit:
                case PsciFunction_CpuOff:
                case PsciFunction_CpuOn:
                case PsciFunction_CpuOn | Smc64Bit:
                case PsciFunction_AffinityInfo:
                case PsciFunction_AffinityInfo | Smc64Bit:
                case PsciFunction_MigrateInfoType:
                case PsciFunction_SystemOff:
                case PsciFunction_SystemReset:
                case PsciFunction_Features:
                    return true;
                default:
                    return false;
            }
        }

        // The virtual CPUs have the same MPIDR as the physical cores they're pinned to: Aff0 is the core number.
        constexpr std::optional<u32> GetVCpuNumber(u64 mpidr)
        {
            if (mpidr < MAX_CORE) {
                return static_cast<u32>(mpidr);
            } else {
                return std::nullopt;
            }
        }

    }

    void HandleSecondaryGuestServiceCall(ExceptionStackFrame *frame)
    {
        VCpu *vcpu = currentCoreCtx->GetCurrentVCpu();
        Guest &guest = vcpu->GetGuest();

        const u32 function = frame->ReadRegister<u32>(0);
        s64 result = PsciResult_NotSupported;

        switch (function) {
            case PsciFunction_Version:
                result = PsciVersion_1_0;
                break;

            case PsciFunction_CpuSuspend:
            case PsciFunction_CpuSuspend | Smc64Bit:
                // We only do standby states, whatever was asked for: that is allowed, and just like wfi.
                WaitForInterrupt();
                result = PsciResult_Success;
                break;

            case PsciFunction_CpuOff:
                // Doesn't return to the guest: the scheduler takes the virtual CPU off on our way out.
                vcpu->RequestPowerOff();
                result = PsciResult_Success;
                break;

            case PsciFunction_CpuOn:
            case PsciFunction_CpuOn | Smc64Bit: {
                const auto target = GetVCpuNumber(frame->ReadRegister(1));
                if (!target) {
                    result = PsciResult_InvalidParameters;
                } else {
                    // The new virtual CPU shares the caller's view of time
                    const bool ok = guest.PowerOnVCpu(*target, frame->ReadRegister(2), frame->ReadRegister(3), vcpu->GetVirtualCounterOffset());
                    result = ok ? PsciResult_Success : PsciResult_AlreadyOn;
                }
                break;
            }

            case PsciFunction_AffinityInfo:
            case PsciFunction_AffinityInfo | Smc64Bit: {
                const auto target = GetVCpuNumber(frame->ReadRegister(1));
                if (!target || frame->ReadRegister(2) != 0) {
                    // We only have one affinity level
                    result = PsciResult_InvalidParameters;
                } else {
                    const bool isOff = guest.GetVCpu(*target).GetState() == VCpu::State::PoweredOff;
                    result = isOff ? AffinityInfo_Off : AffinityInfo_On;
                }
                break;
            }

            case PsciFunction_MigrateInfoType:
                result = MigrateInfoType_NotPresent;
                break;

            case PsciFunction_SystemOff:
            case PsciFunction_SystemReset:
                // There's nobody to restart a guest: a reset stops it too.
                DEBUG("EL2 [core %u]: guest %u has shut down\n", currentCoreCtx->GetCoreId(), guest.GetId());
                guest.PowerOffAllVCpus();
                result = PsciResult_Success;
                break;

            case PsciFunction_Features:
                result = IsImplemented(frame->ReadRegister<u32>(1)) ? PsciResult_Success : PsciResult_NotSupported;
                break;

            default:
                // Messages to the primary guest, the screen and keyboard, pausing it (see hvisor_guest_mailbox.hpp,
                // hvisor_guest_display.hpp, hvisor_guest_pause.hpp)
                if (GuestMailbox::IsMailboxFunction(function)) {
                    GuestMailbox::HandleCall(frame, guest, function);
                    return;
                } else if (GuestDisplay::IsDisplayFunction(function)) {
                    GuestDisplay::HandleCall(frame, guest, function);
                    return;
                } else if (GuestPause::IsPauseFunction(function)) {
                    GuestPause::HandleCall(frame, guest, function);
                    return;
                }
                break;
        }

        frame->WriteRegister(0, static_cast<u64>(result));
    }

}
