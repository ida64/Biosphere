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
#include "hvisor_i_interrupt_task.hpp"
#include "hvisor_synchronization.hpp"
#include "hvisor_transport_interface.hpp"

namespace ams::hvisor {

    struct ExceptionStackFrame;

    struct DebugEventInfo {
        enum Type : u32 {
            None = 0,
            DebuggerBreak,
            Exception,
            CoreOn,
            CoreOff,
            Exit,
            OutputString,
        };

        struct OutputStringInfo {
            uintptr_t address;
            size_t size;
        };

        Type type;
        bool preprocessed;
        bool handled;
        u32 coreId;
        ExceptionStackFrame *frame;
        OutputStringInfo outputString;
    };

    class DebugManager final : public IInterruptTask {
        SINGLETON(DebugManager);
        private:
            std::array<DebugEventInfo, MAX_CORE> m_debugEventInfos{};
            std::array<uintptr_t, MAX_CORE> m_steppingRangeStartAddrs{};
            std::array<uintptr_t, MAX_CORE> m_steppingRangeEndAddrs{};

            alignas(64) std::atomic<u32> m_pausedCoreList{};
            std::atomic<u32> m_singleStepCoreList{};
            Barrier m_pauseBarrier{};
            std::atomic<bool> m_reportingEnabled{};

        private:
            void DoPauseCores(u32 coreList);
            void DoReportEvent(DebugEventInfo::Type type, uintptr_t outputStringAddress, size_t outputStringSize);

        private:
            constexpr DebugManager() = default;

        public:
            // Must be called on every core. On the boot core, this also sets the GDB stub up.
            void Initialize(TransportInterface::Type gdbIfaceType, u32 gdbIfaceId, u32 gdbIfaceFlags);

            void SetReportingEnabled(bool enabled)          { m_reportingEnabled.store(enabled); }

            // Called before returning to the guest. Hypervisor interrupts are serviced during the pause-wait.
            // Returns false if it needs to be called again.
            bool HandlePause();

            DebugEventInfo *GetDebugEvent(u32 coreId)       { return &m_debugEventInfos[coreId]; }
            bool HasDebugEvent(u32 coreId) const
            {
                return IsCorePaused(coreId) && m_debugEventInfos[coreId].type != DebugEventInfo::None;
            }

            // Note: these functions are not reentrant EXCEPT PauseCores(1 << currentCoreId)
            // "Pause" makes sure all cores reaches the pause function before proceeding.
            // "Unpause" doesn't synchronize, it just makes sure the core resumes & that "pause" can be called again.
            void PauseCores(u32 coreList);
            void UnpauseCores(u32 coreList);

            void SetSingleStepCoreList(u32 coreList)        { m_singleStepCoreList.store(coreList); }
            void SetSteppingRange(u32 coreId, uintptr_t startAddr, uintptr_t endAddr)
            {
                m_steppingRangeStartAddrs[coreId] = startAddr;
                m_steppingRangeEndAddrs[coreId] = endAddr;
            }

            u32 GetPausedCoreList() const                   { return m_pausedCoreList.load(); }
            bool IsCorePaused(u32 coreId) const             { return (GetPausedCoreList() & BIT(coreId)) != 0; }

            // Reports an event for the current core, which gets paused
            void ReportEvent(DebugEventInfo::Type type)     { DoReportEvent(type, 0, 0); }
            void ReportOutputStringEvent(uintptr_t address, size_t size)
            {
                DoReportEvent(DebugEventInfo::OutputString, address, size);
            }

            // Both wait for all the cores in the list to have reached the requested state
            void BreakCores(u32 coreList);
            void ContinueCores(u32 coreList);

            std::optional<bool> InterruptTopHalfHandler(u32 irqId, u32 srcCore) final;
            void InterruptBottomHalfHandler(u32 irqId, u32 srcCore) final;
    };

}
