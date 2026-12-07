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
#include "hvisor_guest_config.hpp"
#include "hvisor_synchronization.hpp"
#include "hvisor_vcpu.hpp"
#include "hvisor_virtual_console.hpp"
#include "hvisor_virtual_gic.hpp"

namespace ams::hvisor {

    /*
        A guest: an address space (stage 2 translation tables, identified by a VMID), a virtual
        interrupt controller, and one virtual CPU per physical core.

        Guest 0 is the primary guest, the one the hardware belongs to; see GuestConfig for the others.

        The guests live in memory which is zeroed on every boot, warm boots included: the secondary
        guests do not survive the primary guest putting the system to sleep.
    */
    class Guest final {
        NON_COPYABLE(Guest);
        NON_MOVEABLE(Guest);
        private:
            // With secondary guests, we live in memory which survives deep sleep (see BootInfo), and so do they:
            // there, only what's in .tempbss is lost. Without, there's nothing to keep, and no room to keep it.
#if MAX_GUEST > 1
            static Guest instances[MAX_GUEST];
#else
            TEMPORARY static Guest instances[MAX_GUEST];
#endif

        private:
            u32 m_id = 0;
            uintptr_t m_vttbr = 0;
            GuestConfig m_config{};

            Spinlock m_powerLock{};
            VirtualGic m_virtualGic{};
            VirtualConsole m_console{};
            std::array<VCpu, MAX_CORE> m_vcpus{};

        private:
            void Initialize(u32 id);
            void BuildStage2Tables();

        public:
            constexpr Guest() = default;

            // Boot core only, before stage 2 translation is enabled. On warmboot, the secondary guests
            // are left as they were when the console went to sleep.
            static void InitializeAll();

            static constexpr u32 GetCount()                 { return MAX_GUEST; }
            static Guest &Get(u32 id)                       { return instances[id]; }
            static Guest &GetPrimary()                      { return instances[0]; }

        public:
            u32 GetId() const                               { return m_id; }
            bool IsPrimary() const                          { return m_id == 0; }

            // Value for vttbr_el2: physical address of the stage 2 tables, and VMID
            uintptr_t GetVttbr() const                      { return m_vttbr; }

            // Secondary guests only
            const GuestConfig &GetConfig() const            { return m_config; }

            // Secondary guests only, before they start: where (and with which x0) virtual CPU 0 is to start,
            // once what they run has been loaded (see LoadGuestImage)
            void SetBootParameters(uintptr_t entrypoint, u64 argument)
            {
                m_config.entrypoint = entrypoint;
                m_config.argument = argument;
            }

            // Where in physical memory [ipa, ipa + size) is, if that's all RAM of the guest
            std::optional<uintptr_t> TranslateRamAddress(uintptr_t ipa, size_t size) const;

            VirtualGic &GetVirtualGic()                     { return m_virtualGic; }
            VirtualConsole &GetConsole()                    { return m_console; }
            VCpu &GetVCpu(u32 coreId)                       { return m_vcpus[coreId]; }

            // Bit N is set if virtual CPU N isn't powered off
            u32 GetPoweredOnVCpuMask() const;

            // Power management of the virtual CPUs; these can be called from any core.
            // PowerOnVCpu returns false if the virtual CPU was already on.
            bool PowerOnVCpu(u32 coreId, uintptr_t entrypoint, u64 argument, u64 virtualCounterOffset);
            void PowerOffAllVCpus();

            // Emulation of the guest's devices, other than the GIC distributor. offset and size are those of
            // the access; these return false if the guest has no device at that address.
            bool ReadDeviceRegister(uintptr_t ipa, size_t size, u32 *outValue);
            bool WriteDeviceRegister(uintptr_t ipa, size_t size, u32 value);
    };

}
