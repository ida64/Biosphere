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

#include "hvisor_debug_manager.hpp"
#include "hvisor_core_context.hpp"
#include "hvisor_irq_manager.hpp"

#include "cpu/hvisor_cpu_instructions.hpp"
#include "cpu/hvisor_cpu_interrupt_mask_guard.hpp"
#include "traps/hvisor_traps_single_step.hpp"

#include "gdb/hvisor_gdb_context.hpp"

namespace ams::hvisor {

    constinit DebugManager DebugManager::instance{};

    void DebugManager::DoPauseCores(u32 coreList)
    {
        const u32 currentCoreBit = BIT(currentCoreCtx->GetCoreId());

        u32 desiredList = coreList;
        u32 remainingList = coreList;
        u32 readList = m_pausedCoreList.load();
        do {
            desiredList |= readList;
            remainingList &= ~readList;
        } while (!m_pausedCoreList.compare_exchange_weak(readList, desiredList));

        if (remainingList & ~currentCoreBit) {
            // We need to notify other cores...
            u32 otherCores = remainingList & ~currentCoreBit;
            m_pauseBarrier.Reset(otherCores | currentCoreBit);
            IrqManager::GenerateSgiForList(IrqManager::DebugPauseSgi, otherCores);
            m_pauseBarrier.Join();
        }

        if (remainingList & currentCoreBit) {
            currentCoreCtx->SetPausedFlag(true);
        }

        cpu::sev();
    }

    void DebugManager::Initialize(TransportInterface::Type gdbIfaceType, u32 gdbIfaceId, u32 gdbIfaceFlags)
    {
        if (currentCoreCtx->IsBootCore()) {
            m_debugEventInfos = {};
            m_steppingRangeStartAddrs = {};
            m_steppingRangeEndAddrs = {};
            m_pausedCoreList.store(0);
            m_singleStepCoreList.store(0);
            m_reportingEnabled.store(false);
        }

        // SGI configuration is per-core
        auto &irqMgr = IrqManager::GetInstance();
        irqMgr.Register(*this, IrqManager::DebugPauseSgi, false);
        irqMgr.Register(*this, IrqManager::ReportDebuggerBreakSgi, false);
        irqMgr.Register(*this, IrqManager::DebuggerContinueSgi, false);

#if THERMOSPHERE_DEBUGGER
        if (currentCoreCtx->IsBootCore()) {
            auto &gdbContext = gdb::Context::GetInstance();
            gdbContext.Initialize(gdbIfaceType, gdbIfaceId, gdbIfaceFlags);
            gdbContext.MigrateRxIrq(currentCoreCtx->GetCoreId());
        }
#else
        // Nothing will ever attach: leave the device (and its interrupt) to the guest.
        static_cast<void>(gdbIfaceType);
        static_cast<void>(gdbIfaceId);
        static_cast<void>(gdbIfaceFlags);
#endif
    }

    bool DebugManager::HandlePause()
    {
        u32 coreId = currentCoreCtx->GetCoreId();

        if (IsCorePaused(coreId)) {
            cpu::UnmaskIrq();
            do {
                cpu::wfe();
            } while (IsCorePaused(coreId));
            cpu::MaskIrq();

            if (!m_debugEventInfos[coreId].handled) {
                // Do we still have an unhandled debug event?
                gdb::Context::GetInstance().TrySignalDebugEvent(&m_debugEventInfos[coreId]);
                return false;
            }
        }

        currentCoreCtx->SetPausedFlag(false);

        // Single-step: if inactive and requested, start single step; cancel if active and not requested
        bool singleStepRequested = (m_singleStepCoreList.load() & BIT(coreId)) != 0;
        ExceptionStackFrame *frame = currentCoreCtx->GetGuestFrame();
        auto singleStepState = traps::GetNextSingleStepState(frame);
        if (singleStepRequested) {
            currentCoreCtx->SetSteppingRange(m_steppingRangeStartAddrs[coreId], m_steppingRangeEndAddrs[coreId]);
            if (singleStepState == traps::SingleStepState::Inactive) {
                traps::SetNextSingleStepState(frame, traps::SingleStepState::ActiveNotPending);
            }
        } else if (singleStepState != traps::SingleStepState::Inactive) {
            traps::SetNextSingleStepState(frame, traps::SingleStepState::Inactive);
        }

        return true;
    }

    void DebugManager::PauseCores(u32 coreList)
    {
        cpu::InterruptMaskGuard mg{};
        DoPauseCores(coreList);
    }

    void DebugManager::UnpauseCores(u32 coreList)
    {
        for (u32 coreId: BitsOf{coreList}) {
            if (m_debugEventInfos[coreId].handled) {
                // Discard already handled debug events
                m_debugEventInfos[coreId].type = DebugEventInfo::None;
            }
        }

        m_pausedCoreList &= ~coreList;

        cpu::sev();
    }

    void DebugManager::DoReportEvent(DebugEventInfo::Type type, uintptr_t outputStringAddress, size_t outputStringSize)
    {
        cpu::InterruptMaskGuard mg{};

        bool reportingEnabled = m_reportingEnabled.load();
        if (!reportingEnabled && type != DebugEventInfo::DebuggerBreak) {
            return;
        }

        u32 coreId = currentCoreCtx->GetCoreId();

        DebugEventInfo &info = m_debugEventInfos[coreId];
        info = {};
        info.type = type;
        info.coreId = coreId;
        info.frame = currentCoreCtx->GetGuestFrame();
        info.outputString = { outputStringAddress, outputStringSize };

        // Now, pause ourselves and try to signal we have a debug event
        DoPauseCores(BIT(coreId));

        if (reportingEnabled) {
            IrqManager::EnterInterruptibleHypervisorCode();
            cpu::UnmaskIrq();

            gdb::Context::GetInstance().TrySignalDebugEvent(&info);
        }
    }

    void DebugManager::BreakCores(u32 coreList)
    {
        u32 coreId = currentCoreCtx->GetCoreId();
        if (coreList & ~BIT(coreId)) {
            IrqManager::GenerateSgiForList(IrqManager::ReportDebuggerBreakSgi, coreList & ~BIT(coreId));
        }
        if ((coreList & BIT(coreId)) && !HasDebugEvent(coreId)) {
            ReportEvent(DebugEventInfo::DebuggerBreak);
        }

        // Wait for all cores
        cpu::sevl();
        do {
            cpu::wfe();
        } while ((GetPausedCoreList() & coreList) != coreList);
    }

    void DebugManager::ContinueCores(u32 coreList)
    {
        u32 coreId = currentCoreCtx->GetCoreId();
        if (coreList & ~BIT(coreId)) {
            IrqManager::GenerateSgiForList(IrqManager::DebuggerContinueSgi, coreList & ~BIT(coreId));
        }
        if ((coreList & BIT(coreId)) && IsCorePaused(coreId)) {
            UnpauseCores(BIT(coreId));
        }

        // Wait for all cores
        cpu::sevl();
        do {
            cpu::wfe();
        } while ((GetPausedCoreList() & coreList) != 0);
    }

    std::optional<bool> DebugManager::InterruptTopHalfHandler(u32 irqId, u32)
    {
        switch (irqId) {
            case IrqManager::DebugPauseSgi:
                currentCoreCtx->SetPausedFlag(true);
                m_pauseBarrier.Join();
                return false;
            case IrqManager::ReportDebuggerBreakSgi:
            case IrqManager::DebuggerContinueSgi:
                // See bottom half.
                // Because exceptions (other debug events) are handled with interrupts off, if
                // we get there, there's no race condition possible with ReportEvent
                return true;
            default:
                return {};
        }
    }

    void DebugManager::InterruptBottomHalfHandler(u32 irqId, u32)
    {
        u32 coreId = currentCoreCtx->GetCoreId();
        if (irqId == IrqManager::ReportDebuggerBreakSgi && !HasDebugEvent(coreId)) {
            ReportEvent(DebugEventInfo::DebuggerBreak);
        } else if (irqId == IrqManager::DebuggerContinueSgi && IsCorePaused(coreId)) {
            UnpauseCores(BIT(coreId));
        }
    }

}
