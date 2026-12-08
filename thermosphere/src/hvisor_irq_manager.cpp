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

#include <mutex>

#include "hvisor_irq_manager.hpp"
#include "hvisor_virtual_gic.hpp"
#include "hvisor_core_context.hpp"
#include "hvisor_guest.hpp"
#include "hvisor_hot_swap.hpp"
#include "hvisor_boot_profile.hpp"
#include "hvisor_guest_timers.hpp"
#include "hvisor_scheduler.hpp"
#include "hvisor_transport_interface.hpp"

#include "cpu/hvisor_cpu_interrupt_mask_guard.hpp"
#include "platform/hvisor_platform.hpp"

namespace {

    inline bool CheckGuestTimerInterrupts(ams::hvisor::ExceptionStackFrame *frame, u32 irqId)
    {
        // A thing that might have happened is losing the race vs disabling the guest interrupts
        // Another thing is that the virtual timer might have fired before us updating voff when executing a top half?
        if (irqId == ams::hvisor::platform::GuestVirtualTimerIrqId) {
            u64 cval = THERMOSPHERE_GET_SYSREG(cntv_cval_el0);
            return cval <= ams::hvisor::ComputeCntvct(frame);
        } else if (irqId == ams::hvisor::platform::GuestPhysicalTimerIrqId) {
            return ams::hvisor::CheckRescheduleEmulatedPtimer(frame);
        } else {
            return true;
        }
    }

}

namespace ams::hvisor {

    constinit IrqManager IrqManager::instance{};

    bool IrqManager::IsGuestInterrupt(u32 id)
    {
        // We don't care about the interrupts we don't use
        // Special interrupts id (eg. spurious interrupt id 1023) are also reserved to us
        // because the virtual interface hw itself will generate it for the guest.

        bool ret = id <= GicV2Distributor::maxIrqId;
        ret = ret && id != platform::MaintenanceIrqId;
        ret = ret && id != platform::HypervisorTimerIrqId;
        ret = ret && TransportInterface::FindByIrqId(id) == nullptr;
        return ret;
    }

    void IrqManager::InitializeGic()
    {
        // Reinits the GICD and GICC (for non-secure mode, obviously)
        if (currentCoreCtx->IsBootCore() && currentCoreCtx->IsColdboot()) {
            // Disable interrupt handling & global interrupt distribution
            gicd->ctlr = 0;

            // Get some info
            m_numSharedInterrupts = 32 * (gicd->typer & 0x1F); // number of interrupt lines / 32

            // unimplemented priority bits (lowest significant) are RAZ/WI
            gicd->ipriorityr[0] = 0xFF;
            m_priorityShift = 8 - __builtin_popcount(gicd->ipriorityr[0]);
            m_numPriorityLevels = static_cast<u8>(BIT(__builtin_popcount(gicd->ipriorityr[0])));

            m_numCpuInterfaces = static_cast<u8>(1 + ((gicd->typer >> 5) & 7));
        }

        // Only one core will reset the GIC state for the shared peripheral interrupts

        u32 numInterrupts = 32;
        if (currentCoreCtx->IsBootCore()) {
            numInterrupts += m_numSharedInterrupts;
        }

        // Filter all interrupts
        gicc->pmr = 0;

        // Disable interrupt preemption
        gicc->bpr = 7;

        // Note: the GICD I...n regs are banked for private interrupts

        // Disable all interrupts, clear active status, clear pending status
        for (u32 i = 0; i < numInterrupts / 32; i++) {
            gicd->icenabler[i] = 0xFFFFFFFF;
            gicd->icactiver[i] = 0xFFFFFFFF;
            gicd->icpendr[i] = 0xFFFFFFFF;
        }

        // Set priorities to lowest
        for (u32 i = 0; i < numInterrupts; i++) {
            gicd->ipriorityr[i] = 0xFF;
        }

        // Reset icfgr, itargetsr for shared peripheral interrupts
        for (u32 i = 32 / 16; i < numInterrupts / 16; i++) {
            gicd->icfgr[i] = 0x55555555;
        }

        for (u32 i = 32; i < numInterrupts; i++) {
            gicd->itargetsr[i] = 0;
        }

        // Now, reenable interrupts

        // Enable the distributor
        if (currentCoreCtx->IsBootCore()) {
            gicd->ctlr = 1;
        }

        // Enable the CPU interface. Set EOIModeNS=1 (split prio drop & deactivate priority)
        gicc->ctlr = BIT(9) | 1;

        // Disable interrupt filtering
        gicc->pmr = 0xFF;
    }

    void IrqManager::DoConfigureInterrupt(u32 id, u8 prio, bool isLevelSensitive)
    {
        ClearInterruptEnabled(id);
        ClearInterruptPending(id);
        if (id >= 32) {
            SetInterruptMode(id, !isLevelSensitive);
            SetInterruptTargets(id, 0xFF); // all possible processors
        }
        SetInterruptPriority(id, prio);
        SetInterruptEnabled(id);
    }

    void IrqManager::Initialize()
    {
        cpu::InterruptMaskGuard mg{};
        std::scoped_lock lk{m_lock};

        InitializeGic();
        VirtualGic::InitializeCpuInterface();
    }

    void IrqManager::Register(IInterruptTask &task, u32 id, bool isLevelSensitive, u8 prio)
    {
        cpu::InterruptMaskGuard mg{};
        std::scoped_lock lk{m_lock};

        DoConfigureInterrupt(id, prio, isLevelSensitive);

        // Note: the list is only ever modified by the boot core, before it handles any interrupt:
        // the other cores register the very same tasks to configure their own private interrupts.
        if (!task.IsLinked()) {
            m_interruptTaskList.push_back(task);
        }
    }

    void IrqManager::SetInterruptAffinity(u32 id, u8 affinity)
    {
        cpu::InterruptMaskGuard mg{};
        std::scoped_lock lk{m_lock};

        SetInterruptTargets(id, affinity);
    }

    void IrqManager::HandleInterrupt(ExceptionStackFrame *frame)
    {
        // Acknowledge the interrupt. Interrupt goes from pending to active.
        u32 iar = AcknowledgeIrq();
        u32 irqId = iar & 0x3FF;
        u32 srcCore = (iar >> 10) & 7;

        // Hot swap, development aid: where the other instance's boot is (see there)
        HotSwap::SampleAlternateBoot(frame, irqId);
        // Where the guest's time goes while it boots (see BootProfile)
        BootProfile::SampleGuest(frame);

        //DEBUG("EL2 [core %u]: Received irq %x\n", currentCoreCtx->GetCoreId(), irqId);
        if (irqId == GicV2Distributor::spuriousIrqId) {
            // Spurious interrupt received
            return;
        } else if (!CheckGuestTimerInterrupts(frame, irqId)) {
            // Deactivate the interrupt, return ASAP
            DropCurrentInterruptPriority(iar);
            DeactivateCurrentInterrupt(iar);
            return;
        }

        const bool isGuestInterrupt = irqId >= 16 && IsGuestInterrupt(irqId);
        IInterruptTask *taskForBottomHalf = nullptr;

        if (!isGuestInterrupt) {
            // Host interrupts
            // Try all handlers and see which one fits.
            // Top halves may block on other cores (barriers, transport interface lock), and those cores
            // may be handling interrupts too: we must not hold our lock here. See also Register.
            for (IInterruptTask &task: instance.m_interruptTaskList) {
                auto b = task.InterruptTopHalfHandler(irqId, srcCore);
                if (b) {
                    taskForBottomHalf = *b ? &task : nullptr;
                    break;
                }
            }
        }

        DropCurrentInterruptPriority(iar);

        {
            std::scoped_lock lk{instance.m_lock};
            VCpu *current = currentCoreCtx->GetCurrentVCpu();

            if (isGuestInterrupt) {
                // Whose is it? The timers are those of the virtual CPU which is loaded on this core.
                // Everything else is hardware, and the hardware belongs to the primary guest.
                const bool isTimer = irqId == platform::GuestVirtualTimerIrqId || irqId == platform::GuestPhysicalTimerIrqId;
                Guest &owner = isTimer ? current->GetGuest() : Guest::GetPrimary();

                // The interrupt stays active until the guest deactivates it (through the list registers)
                owner.GetVirtualGic().EnqueuePhysicalIrq(irqId);

                if (&owner != &current->GetGuest()) {
                    // Don't make it wait for the end of the time slice of whoever is running
                    Scheduler::RequestReschedule(currentCoreCtx->GetCoreId());
                }
            } else {
                DeactivateCurrentInterrupt(iar);
            }

            current->GetGuest().GetVirtualGic().UpdateState();
        }

        if (taskForBottomHalf != nullptr) {
            // Unmasking the irq signal is left at the discretion of the bottom half handler
            EnterInterruptibleHypervisorCode();
            taskForBottomHalf->InterruptBottomHalfHandler(irqId, srcCore);
        }
    }
}
