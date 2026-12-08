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

#include <mutex>

#include "hvisor_guest.hpp"
#include "hvisor_generic_timer.hpp"
#include "hvisor_scheduler.hpp"
#include "hvisor_core_context.hpp"

#include "cpu/hvisor_cpu_mmu.hpp"
#include "platform/hvisor_platform.hpp"

namespace ams::hvisor {

    namespace {

        using Stage2L1Builder = cpu::MmuTableBuilder<1, platform::Stage2AddressSpaceSize, true>;
        using Stage2L2Builder = Stage2L1Builder::NextLevelBuilder;
        using Stage2L3Builder = Stage2L2Builder::NextLevelBuilder;

        // The registers of the GIC CPU interface fit in two pages on every GICv2
        constexpr size_t GicCpuInterfaceSize = 0x2000;

        constexpr size_t VmidShift = 48;

#if MAX_GUEST > 1
        // Stage 2 tables of a secondary guest: the L1 table, an L2 table for the gigabyte its RAM is in,
        // and an L2 and an L3 table for where the GIC is.
        enum SecondaryGuestTable {
            SecondaryGuestTable_L1 = 0,
            SecondaryGuestTable_L2Ram,
            SecondaryGuestTable_L2Gic,
            SecondaryGuestTable_L3Gic,

            SecondaryGuestTable_Count,
        };

        // Kept across deep sleep, see Guest::instances
        alignas(0x1000) u64 g_secondaryGuestStage2Tables[MAX_GUEST - 1][SecondaryGuestTable_Count][0x1000 / sizeof(u64)];
#endif

    }

    Guest Guest::instances[MAX_GUEST];

    void Guest::InitializeAll()
    {
        const u32 count = CoreContext::IsColdboot() ? GetCount() : 1;
        for (u32 id = 0; id < count; id++) {
            instances[id].Initialize(id);
        }
    }

    void Guest::Initialize(u32 id)
    {
        m_id = id;

        for (u32 coreId = 0; coreId < MAX_CORE; coreId++) {
            m_vcpus[coreId].Initialize(this, coreId);
        }

        m_virtualGic.Initialize(this);
        m_console.Initialize(id);

        if (IsPrimary()) {
            // The primary guest sees the physical memory map, minus what the platform takes from it. VMID 0.
            m_vttbr = platform::ConfigureStage2();
        } else if (platform::AreSecondaryGuestsPresent()) {
            m_config = platform::GetSecondaryGuestConfig(id);
            BuildStage2Tables();
        }
    }

    std::optional<uintptr_t> Guest::TranslateRamAddress(uintptr_t ipa, size_t size) const
    {
        if (ipa + size < ipa) {
            return {};
        } else if (IsPrimary()) {
            // Its RAM is where it is in physical memory
            return platform::IsPrimaryGuestRam(ipa, size) ? std::optional{ipa} : std::nullopt;
        } else if (ipa >= m_config.ramIpa && ipa + size <= m_config.ramIpa + m_config.ramSize) {
            return m_config.ramPa + (ipa - m_config.ramIpa);
        } else {
            return {};
        }
    }

    void Guest::BuildStage2Tables()
    {
#if MAX_GUEST > 1
        using namespace cpu;

        constexpr u64 ramAttribs    = MMU_S2AP_RW | MMU_MEMATTR_UNCHANGED | MMU_INNER_SHAREABLE;
        constexpr u64 deviceAttribs = MMU_XN | MMU_S2AP_RW | MMU_MEMATTR_DEVICE_NGNRE | MMU_INNER_SHAREABLE;

        constexpr size_t l1BlockSize = Stage2L1Builder::blockSize;
        constexpr size_t l2BlockSize = Stage2L2Builder::blockSize;

        const uintptr_t ramIpa = m_config.ramIpa;
        const uintptr_t ramEndIpa = ramIpa + m_config.ramSize;
        const uintptr_t gicIpa = platform::GiccPhysicalAddress;

        ENSURE(m_config.ramSize != 0);
        ENSURE(((ramIpa | m_config.ramPa | m_config.ramSize) & (l2BlockSize - 1)) == 0);
        ENSURE(ramEndIpa <= BITL(platform::Stage2AddressSpaceSize));
        ENSURE((ramIpa & ~(l1BlockSize - 1)) == ((ramEndIpa - 1) & ~(l1BlockSize - 1)));

        // The GIC's 2MB must not be part of the RAM
        ENSURE((gicIpa & ~(l2BlockSize - 1)) >= ramEndIpa || (gicIpa & ~(l2BlockSize - 1)) + l2BlockSize <= ramIpa);

        auto &tables = g_secondaryGuestStage2Tables[m_id - 1];

        Stage2L1Builder l1{tables[SecondaryGuestTable_L1]};
        l1.InitializeTable();

        // RAM
        Stage2L2Builder l2Ram = l1.MapTable(ramIpa, tables[SecondaryGuestTable_L2Ram]);
        l2Ram.InitializeTable();
        l2Ram.MapBlockRange(ramIpa, m_config.ramPa, m_config.ramSize, ramAttribs);

        // GIC: the CPU interface the guest sees is the virtual one. The distributor is left unmapped,
        // it is trapped and emulated; so is the console.
        Stage2L2Builder l2Gic = l2Ram;
        if ((gicIpa & ~(l1BlockSize - 1)) != (ramIpa & ~(l1BlockSize - 1))) {
            l2Gic = l1.MapTable(gicIpa, tables[SecondaryGuestTable_L2Gic]);
            l2Gic.InitializeTable();
        }

        Stage2L3Builder l3Gic = l2Gic.MapTable(gicIpa, tables[SecondaryGuestTable_L3Gic]);
        l3Gic.InitializeTable();
        l3Gic.MapBlockRange(platform::GiccPhysicalAddress, platform::GicvPhysicalAddress, GicCpuInterfaceSize, deviceAttribs);

        m_vttbr = Va2Pa(tables[SecondaryGuestTable_L1]) | (static_cast<u64>(m_id) << VmidShift);
#else
        PANIC("Secondary guests are not enabled in this build\n");
#endif
    }

    u32 Guest::GetPoweredOnVCpuMask() const
    {
        u32 mask = 0;
        for (u32 coreId = 0; coreId < MAX_CORE; coreId++) {
            if (m_vcpus[coreId].GetState() != VCpu::State::PoweredOff) {
                mask |= BIT(coreId);
            }
        }
        return mask;
    }

    bool Guest::PowerOnVCpu(u32 coreId, uintptr_t entrypoint, u64 argument, u64 virtualCounterOffset)
    {
        bool ok;
        {
            std::scoped_lock lk{m_powerLock};
            ok = m_vcpus[coreId].PowerOn(entrypoint, argument, GenericTimer::GetSystemTick(), virtualCounterOffset);
        }

        if (ok) {
            Scheduler::RequestReschedule(coreId);
        }
        return ok;
    }

    void Guest::PowerOffAllVCpus()
    {
        for (u32 coreId = 0; coreId < MAX_CORE; coreId++) {
            m_vcpus[coreId].RequestPowerOff();
            Scheduler::RequestReschedule(coreId);
        }
    }

    bool Guest::ReadDeviceRegister(uintptr_t ipa, size_t size, u32 *outValue)
    {
        if (!IsPrimary() && (ipa & ~0xFFFul) == m_config.consoleIpa) {
            *outValue = m_console.ReadRegister(ipa & 0xFFF);
            return true;
        }

        // The primary guest sees physical addresses
        return IsPrimary() && platform::ReadPrimaryGuestDeviceRegister(ipa, size, outValue);
    }

    bool Guest::WriteDeviceRegister(uintptr_t ipa, size_t size, u32 value)
    {
        if (!IsPrimary() && (ipa & ~0xFFFul) == m_config.consoleIpa) {
            m_console.WriteRegister(ipa & 0xFFF, value);
            return true;
        }

        // The primary guest sees physical addresses
        return IsPrimary() && platform::WritePrimaryGuestDeviceRegister(ipa, size, value);
    }

}
