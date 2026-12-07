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

    struct ExceptionStackFrame;
    class CoreContext;
    class VCpu;

    register CoreContext *currentCoreCtx asm("x18");

    class alignas(64) CoreContext final {
        // This should be 64-byte big
        NON_COPYABLE(CoreContext);
        NON_MOVEABLE(CoreContext);
        private:
            // Initialized before the BSS is cleared, hence explicitly placed in .data (see the .cpp)
            static std::array<CoreContext, MAX_CORE> instances;
            static std::atomic<u32> activeCoreMask;
            static bool coldboot; // "coldboot" to be 'true' on init & thus not in BSS

        private:
            ExceptionStackFrame *m_guestFrame = nullptr;

            u64 m_kernelArgument = 0;
            uintptr_t m_kernelEntrypoint = 0;
        
            u32 m_coreId = 0;
            bool m_bootCore = false;

            // Debug features
            bool m_wasPaused = false;
            uintptr_t m_steppingRangeStartAddr = 0;
            uintptr_t m_steppingRangeEndAddr = 0;

            // The virtual CPU this core is running, or was last running (see Scheduler)
            VCpu *m_currentVCpu = nullptr;

        private:
            constexpr CoreContext() = default;

        public:
            static void InitializeCoreInstance(u32 coreId, bool isBootCore, u64 argument);

            static CoreContext &GetInstanceFor(u32 coreId)                  { return instances[coreId]; }
            static u32 GetActiveCoreMask()                                  { return activeCoreMask.load(); }
            static void SetCurrentCoreActive()
            {
                activeCoreMask |= BIT(currentCoreCtx->m_coreId);
            }
            static bool IsColdboot()                                        { return coldboot; }

        public:
            constexpr ExceptionStackFrame *GetGuestFrame() const            { return m_guestFrame; }
            constexpr void SetGuestFrame(ExceptionStackFrame *frame)        { m_guestFrame = frame; }

            constexpr u64 GetKernelArgument() const                         { return m_kernelArgument; }
            constexpr void SetKernelArgument(u64 argument)                  { m_kernelArgument = argument; }

            constexpr u64 GetKernelEntrypoint() const                       { return m_kernelEntrypoint; }

            constexpr u32 GetCoreId() const                                 { return m_coreId; }
            constexpr bool IsBootCore() const                               { return m_bootCore; }

            void SetKernelEntrypoint(uintptr_t ep, bool warmboot = false)
            {
                if (warmboot) {
                    // No race possible, only possible transition is 1->0 and we only really check IsColdboot() at init time
                    // And CPU_SUSPEND should only be called with only one core left.
                    coldboot = false;
                }
                m_kernelEntrypoint = ep;
            }

            constexpr bool WasPaused() const                                { return m_wasPaused; }
            constexpr void SetPausedFlag(bool wasPaused)                    { m_wasPaused = wasPaused; }

            constexpr auto GetSteppingRange() const
            {
                return std::tuple{m_steppingRangeStartAddr, m_steppingRangeEndAddr};
            }
            constexpr void SetSteppingRange(uintptr_t startAddr, uintptr_t endAddr)
            {
                m_steppingRangeStartAddr = startAddr;
                m_steppingRangeEndAddr = endAddr;
            }

            constexpr VCpu *GetCurrentVCpu() const                          { return m_currentVCpu; }
            constexpr void SetCurrentVCpu(VCpu *vcpu)                       { m_currentVCpu = vcpu; }
    };
}
