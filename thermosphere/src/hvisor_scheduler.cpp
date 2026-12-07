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

#include "hvisor_scheduler.hpp"
#include "hvisor_core_context.hpp"
#include "hvisor_generic_timer.hpp"
#include "hvisor_guest.hpp"
#include "hvisor_irq_manager.hpp"
#include "hvisor_guest_pause.hpp"

#include "cpu/hvisor_cpu_instructions.hpp"
#include "cpu/hvisor_cpu_interrupt_mask_guard.hpp"

namespace ams::hvisor {

    namespace {

        constexpr u64 TimeSlicesPerSecond = 1000;

    }

    constinit std::array<Scheduler::PerCoreData, MAX_CORE> Scheduler::perCoreData{};
    constinit u64 Scheduler::timeSliceTicks = 0;

    bool Scheduler::CanRun(const VCpu &vcpu)
    {
        return vcpu.IsRunnable() && !(vcpu.GetGuest().IsPrimary() && GuestPause::IsPrimaryPaused());
    }

    VCpu *Scheduler::PickNext(VCpu *current)
    {
        // The next one in guest order which can run, other than the current one
        const u32 coreId = currentCoreCtx->GetCoreId();
        const u32 numGuests = Guest::GetCount();
        const u32 currentGuestId = current->GetGuest().GetId();

        for (u32 i = 1; i < numGuests; i++) {
            VCpu &candidate = Guest::Get((currentGuestId + i) % numGuests).GetVCpu(coreId);
            if (CanRun(candidate)) {
                return &candidate;
            }
        }

        return nullptr;
    }

    void Scheduler::InitializeForCurrentCore(ExceptionStackFrame *frame)
    {
        const u32 coreId = currentCoreCtx->GetCoreId();

        if (currentCoreCtx->IsBootCore()) {
            timeSliceTicks = THERMOSPHERE_GET_SYSREG(cntfrq_el0) / TimeSlicesPerSecond;
        }

        perCoreData[coreId].timeSliceEnd = 0;
        perCoreData[coreId].rescheduleRequested.store(false);
        perCoreData[coreId].running = false;

        VCpu &vcpu = Guest::GetPrimary().GetVCpu(coreId);
        vcpu.AdoptCurrentContext(frame);
        currentCoreCtx->SetCurrentVCpu(&vcpu);
    }

    void Scheduler::RequestReschedule(u32 coreId)
    {
        perCoreData[coreId].rescheduleRequested.store(true);

        if (coreId != currentCoreCtx->GetCoreId()) {
            // Get the core out of the guest (or out of its idle wait). This SGI does nothing by itself,
            // which is what we want: the core reschedules on its way back.
            IrqManager::GenerateSgiForList(IrqManager::VgicUpdateSgi, BIT(coreId));
        }
    }

    void Scheduler::Reschedule(ExceptionStackFrame *frame)
    {
        const u32 coreId = currentCoreCtx->GetCoreId();
        const u32 numGuests = Guest::GetCount();
        PerCoreData &data = perCoreData[coreId];

        VCpu *current = currentCoreCtx->GetCurrentVCpu();
        bool wantSwitch = false;
        u64 now = GenericTimer::GetSystemTick();

        // What ran until now
        if (data.running) {
            GuestPause::AccountRunTime(current->GetGuest().GetId(), now - data.runningSince);
            data.running = false;
        }

        // The next thing anything here waits for, merged into deadline
        auto merge = [](std::optional<u64> &deadline, std::optional<u64> d) {
            if (d && (!deadline || *d < *deadline)) {
                deadline = d;
            }
        };

        for (;;) {
            now = GenericTimer::GetSystemTick();
            GuestPause::Update(now);

            // Bring the virtual CPUs of this core up to date with what happened to them
            for (u32 i = 0; i < numGuests; i++) {
                VCpu &vcpu = Guest::Get(i).GetVCpu(coreId);
                switch (vcpu.GetState()) {
                    case VCpu::State::Stopping:
                        vcpu.CompletePowerOff();
                        break;
                    case VCpu::State::Blocked:
                        if (vcpu.HasWakeupCondition(now) && vcpu.Wake() && &vcpu != current) {
                            // It has been waiting for this, let it run now
                            wantSwitch = true;
                        }
                        break;
                    default:
                        break;
                }
            }

            wantSwitch = data.rescheduleRequested.exchange(false) || wantSwitch || now >= data.timeSliceEnd;

            VCpu *next = PickNext(current);
            if (CanRun(*current) && current->IsLoaded() && (next == nullptr || !wantSwitch)) {
                // Keep going
                break;
            }

            if (next == nullptr && CanRun(*current)) {
                // The current one was powered off and on again since it last ran: it has to be reloaded
                next = current;
            }

            if (next != nullptr) {
                if (current->IsLoaded()) {
                    current->SaveContext(frame);
                }

                // Note: the core's current virtual CPU has to be the new one while it is being loaded,
                // this is how the virtual GIC knows the hardware now is its own.
                current = next;
                currentCoreCtx->SetCurrentVCpu(current);
                current->LoadContext(frame);

                data.timeSliceEnd = now + timeSliceTicks;
                break;
            }

            // Nothing can run. Wait for an interrupt: either it gives one of our virtual CPUs something
            // to do, or it is the timer telling us one of them has a (guest) timer which has expired.
            GuestPause::AcknowledgeStop();
            std::optional<u64> deadline = GuestPause::GetNextCheck(now);
            for (u32 i = 0; i < numGuests; i++) {
                const VCpu &vcpu = Guest::Get(i).GetVCpu(coreId);
                if (vcpu.GetState() == VCpu::State::Blocked) {
                    merge(deadline, vcpu.GetNextTimerDeadline());
                }
            }

            // The guest timers themselves must not fire while we're here
            IrqManager::EnterInterruptibleHypervisorCode();

            if (deadline) {
                GenericTimer::SetDeadline(*deadline);
            } else {
                GenericTimer::Cancel();
            }

            // Interrupts are still masked: wfi returns as soon as one is pending, even if that happened
            // right before we got here, so there is no window for a lost wake up. We then let it in.
            cpu::wfi();
            cpu::UnmaskIrq();
            cpu::isb();
            cpu::MaskIrq();

            if (currentCoreCtx->WasPaused()) {
                // The debugger wants this core stopped: that's for our caller to deal with, before anything runs
                return;
            }
        }

        // Timer: the end of the time slice if someone else wants to run, the next thing a
        // waiting virtual CPU is waiting for, and the end of a pause.
        std::optional<u64> deadline = GuestPause::GetNextCheck(now);
        if (PickNext(current) != nullptr) {
            if (now >= data.timeSliceEnd) {
                data.timeSliceEnd = now + timeSliceTicks;
            }
            merge(deadline, data.timeSliceEnd);
        }
        for (u32 i = 0; i < numGuests; i++) {
            const VCpu &vcpu = Guest::Get(i).GetVCpu(coreId);
            if (&vcpu != current && vcpu.GetState() == VCpu::State::Blocked) {
                merge(deadline, vcpu.GetNextTimerDeadline());
            }
        }

        if (deadline) {
            GenericTimer::SetDeadline(*deadline);
        } else {
            GenericTimer::Cancel();
        }

        data.running = true;
        data.runningSince = now;
    }

}
