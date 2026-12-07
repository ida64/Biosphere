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
#include "hvisor_core_context.hpp"
#include "cpu/hvisor_cpu_exception_sysregs.hpp"
#include "hvisor_irq_manager.hpp"
#include "platform/hvisor_platform.hpp"

namespace ams::hvisor {

    class Guest;

    /*
        The virtual interrupt controller of a guest: an emulated GICv2 distributor, plus the management of
        the GIC virtual interface (list registers) for whichever of its virtual CPUs is loaded on a core.

        The primary guest controls the physical interrupts it is given; the other guests only get SGIs and
        the timer interrupts.

        All of this is protected by the irq manager's lock.
    */
    class VirtualGic final {
        NON_COPYABLE(VirtualGic);
        NON_MOVEABLE(VirtualGic);
        public:
            static constexpr size_t maxListRegisters = 16;

            // What needs to be saved/restored when another virtual CPU gets to use the core
            struct CpuInterfaceState {
                std::array<u32, maxListRegisters> listRegisters;
                u32 vmcr;
                u32 apr;
                u32 hcr;
            };

        private:
            // Same as in the irq manager. Not initialized from its members, as that would need a dynamic initializer.
            static inline volatile auto *const gicd = reinterpret_cast<volatile GicV2Distributor *>(MemoryMap::gicdVa);
            static inline volatile auto *const gich = reinterpret_cast<volatile GicV2VirtualInterfaceController *>(MemoryMap::gichVa);

            // Architectural properties
            static constexpr u32 priorityShift = 3;
            static constexpr u32 numPriorityLevels = BIT(8 - priorityShift);

            // List managament constants
            static constexpr u32 spiEndIndex = GicV2Distributor::maxIrqId + 1 - 32;
            static constexpr u32 maxNumIntStates = spiEndIndex + MAX_CORE * 32;
            static constexpr u32 virqListEndIndex = maxNumIntStates;
            static constexpr u32 virqListInvalidIndex = virqListEndIndex + 1;

        private:
            struct VirqState {
                u32 listPrev        : 11;
                u32 listNext        : 11;
                u32 irqId           : 10;
                u32 priority        : 5;
                bool pending        : 1;
                bool active         : 1;
                bool handled        : 1;
                bool pendingLatch   : 1;
                bool edgeTriggered  : 1;
                u32 coreId          : 3;
                u32 targetList      : 8;
                u32 srcCoreId       : 3;
                bool enabled        : 1;
                u64                 : 0;

                constexpr bool IsPending() const
                {
                    return pendingLatch || (!edgeTriggered && pending);
                }
                constexpr void SetPending()
                {
                    if (!edgeTriggered) {
                        pending = true;
                    } else {
                        pendingLatch = true;
                    }
                }
                constexpr void ClearPendingLine()
                {
                    // Don't clear pending latch status
                    pending = false;
                }
                constexpr void ClearPendingOnAck()
                {
                    // On ack, both pending line status and latch are cleared
                    pending = false;
                    pendingLatch = false;
                }
                constexpr bool IsQueued() const
                {
                    return listPrev != virqListInvalidIndex && listNext != virqListInvalidIndex;
                }
            };


            // Intrusive doubly-linked list of interrupt states, linked by index into the state storage.
            class VirqQueue final {
                private:
                    VirqState *m_first = nullptr;
                    VirqState *m_last = nullptr;
                    VirqState *m_storage = nullptr;

                private:
                    constexpr u32 GetStateIndex(const VirqState &elem) const { return static_cast<u32>(&elem - m_storage); }

                    // Note: not a valid pointer -- one past the end
                    constexpr VirqState *GetEnd() const { return m_storage + virqListEndIndex; }

                public:
                    class iterator {
                        friend class VirqQueue;
                        private:
                            VirqState *m_node = nullptr;
                            VirqState *m_storage = nullptr;

                        private:
                            constexpr iterator(VirqState *node, VirqState *storage) : m_node{node}, m_storage{storage} {}

                        public:
                            using iterator_category = std::forward_iterator_tag;
                            using value_type = VirqState;
                            using difference_type = ptrdiff_t;
                            using pointer = VirqState *;
                            using reference = VirqState &;

                            constexpr iterator() = default;

                            constexpr bool operator==(const iterator &other) const { return m_node == other.m_node; }
                            constexpr reference operator*() const { return *m_node; }
                            constexpr pointer operator->() const { return m_node; }

                            constexpr iterator &operator++()
                            {
                                m_node = m_storage + m_node->listNext;
                                return *this;
                            }

                            constexpr iterator operator++(int)
                            {
                                iterator v{*this};
                                ++(*this);
                                return v;
                            }
                    };

                public:
                    constexpr void Initialize(VirqState *storage)
                    {
                        m_storage = storage;
                        m_first = m_last = GetEnd();
                    }

                    constexpr iterator begin() const { return iterator{m_first, m_storage}; }
                    constexpr iterator end() const { return iterator{GetEnd(), m_storage}; }

                    // Inserts elem before pos
                    iterator insert(iterator pos, VirqState &elem);

                    // Inserts elem in a stable sorted way (by priority, then by whether it was in a list register)
                    iterator insert(VirqState &elem);

                    // Both return the iterator following the erased element
                    iterator erase(iterator pos);
                    iterator erase(VirqState &elem) { return erase(iterator{&elem, m_storage}); }

                    template<typename Pred>
                    void erase_if(Pred p)
                    {
                        for (iterator it = begin(); it != end(); ) {
                            if (p(*it)) {
                                it = erase(it);
                            } else {
                                ++it;
                            }
                        }
                    }
            };


            private:
                static void NotifyOtherCoreList(u32 coreList)
                {
                    coreList &= ~BIT(currentCoreCtx->GetCoreId());
                    if (coreList != 0) {
                        IrqManager::GenerateSgiForList(IrqManager::VgicUpdateSgi, coreList);
                    }
                }

                static void NotifyAllOtherCores()
                {
                    IrqManager::GenerateSgiForAllOthers(IrqManager::VgicUpdateSgi);
                }

                static u64 GetEmptyListStatusRegister()
                {
                    return static_cast<u64>(gich->elsr1) << 32 | static_cast<u64>(gich->elsr0);
                }

                static u64 GetNumberOfFreeListRegisters()
                {
                    return __builtin_popcountll(GetEmptyListStatusRegister());
                }

            private:
                // Handles the maintenance interrupt and the "update" SGI, for the guest running on the core
                class InterruptTask final : public IInterruptTask {
                    public:
                        constexpr InterruptTask() = default;
                        std::optional<bool> InterruptTopHalfHandler(u32 irqId, u32) final;
                };

                static InterruptTask interruptTask;
                static u8 numListRegisters;

            private:
                Guest *m_guest = nullptr;

                // Note: we reset the GIC on wakeup-from-sleep, and expect the guest OS to save/restore state if needed
                std::array<VirqState, maxNumIntStates> m_virqStates{};
                std::array<std::array<u8, 32>, MAX_CORE> m_incomingSgiPendingSources{};
                std::array<u64, MAX_CORE> m_usedLrMap{};

                VirqQueue m_virqPendingQueue{};
                bool m_distributorEnabled = false;

            private:
                // Precondition: id <= GicV2Distributor::maxIrqId
                VirqState &GetVirqState(u32 coreId, u32 id)
                {
                    return id >= 32 ? m_virqStates[id - 32] : m_virqStates[spiEndIndex + 32 * coreId + id];
                }

                VirqState &GetVirqState(u32 id) { return GetVirqState(currentCoreCtx->GetCoreId(), id); }

                // Whether the guest can use that interrupt at all
                bool IsInterruptAvailable(u32 id) const;

                // Whether the guest's configuration of that interrupt is to be applied to the physical one
                bool ControlsPhysicalInterrupt(u32 id) const;

                // Whether the virtual interface hardware of the current core currently is this guest's
                bool IsLoadedOnCurrentCore() const;

                void HandleMaintenanceInterrupt();

                // Whether the given virtual CPU can be given that (pending) interrupt
                static constexpr bool IsDeliverableTo(const VirqState &state, u32 coreId)
                {
                    if (state.irqId < 32 && state.coreId != coreId) {
                        // SGIs and PPIs belong to one virtual CPU
                        return false;
                    }

                    return state.enabled && (state.irqId < 32 || (state.targetList & BIT(coreId)) != 0);
                }

                void SetDistributorControlRegister(u32 value)
                {
                    // We implement a virtual distributor/interface w/o security extensions.
                    // Moreover, we forward all interrupts as Group 0 so that non-secure code that assumes GICv2
                    // *with* security extensions (and thus all interrupts fw as group 1 there) still works (bit are in the same positions).

                    // We don't implement Group 1 interrupts, either (so that's similar to GICv1).
                    bool old = m_distributorEnabled;
                    m_distributorEnabled = (value & 1) != 0;

                    // Enable bit is actually just a global enable bit for all irq forwarding, other functions of the GICD aren't affected by it
                    if (old != m_distributorEnabled) {
                        NotifyAllOtherCores();
                    }
                }

                u32 GetDistributorControlRegister(void)
                {
                    return m_distributorEnabled ? 1 : 0;
                }

                u32 GetDistributorTypeRegister(void)
                {
                    // See above comment.
                    // Therefore, LSPI = 0, SecurityExtn = 0, rest = from physical distributor
                    return IrqManager::GetTypeRegister() & 0x7F;
                }

                u32 GetDistributorImplementerIdentificationRegister(void)
                {
                    u32 iidr = 'A' << 24; // Product Id: Atmosphère (?)
                    iidr |= 2 << 16;    // Major revision 2 (GICv2)
                    iidr |= 0 << 12;    // Minor revision 0
                    iidr |= 0x43B;      // Implementer: Arm (value copied from physical GICD)
                    return iidr;
                }

                bool GetInterruptEnabledState(u32 id)
                {
                    // SGIs are always enabled
                    return id < 16 || (IsInterruptAvailable(id) && GetVirqState(currentCoreCtx->GetCoreId(), id).enabled);
                }

                u8 GetInterruptPriorityByte(u32 id)
                {
                    return IsInterruptAvailable(id) ? GetVirqState(currentCoreCtx->GetCoreId(), id).priority << priorityShift : 0;
                }

                u8 GetInterruptTargets(u16 id)
                {
                    // For SGIs & PPIs, itargetsr is banked and contains the CPU ID
                    return (id < 32 || IsInterruptAvailable(id)) ? GetVirqState(id).targetList : 0;
                }

                u32 GetInterruptConfigBits(u16 id)
                {
                    u32 oneNModel = id < 32 || !IsInterruptAvailable(id) ? 0 : 1;
                    return (IsInterruptAvailable(id) && GetVirqState(id).edgeTriggered) ? 2 | oneNModel : oneNModel;
                }

                u32 GetPeripheralId2Register(void)
                {
                    return 2u << 4;
                }

                void SetInterruptEnabledState(u32 id);
                void ClearInterruptEnabledState(u32 id);
                void SetInterruptPriorityByte(u32 id, u8 priority);
                void SetInterruptTargets(u32 id, u8 coreList);
                void SetInterruptConfigBits(u32 id, u32 config);
                void SetSgiPendingState(u32 id, u32 coreId, u32 srcCoreId);
                void SendSgi(u32 id, GicV2Distributor::SgirTargetListFilter filter, u32 coreList);

                void ResampleVirqLevel(VirqState &state);
                void CleanupPendingQueue();
                size_t ChoosePendingInterrupts(VirqState *chosen[], size_t maxNum);

                volatile GicV2VirtualInterfaceController::ListRegister *AllocateListRegister(void)
                {
                    u32 ff = __builtin_ffsll(GetEmptyListStatusRegister());
                    if (ff == 0) {
                        return nullptr;
                    } else {
                        m_usedLrMap[currentCoreCtx->GetCoreId()] |= BITL(ff - 1);
                        return &gich->lr[ff - 1];
                    }
                }

                void PushListRegisters(VirqState *chosen[], size_t num);
                bool UpdateListRegister(volatile GicV2VirtualInterfaceController::ListRegister *lr);
                void SyncListRegisters();

            public:
                constexpr VirtualGic() = default;

                // For convenience (when trapping lower-el data aborts):
                static constexpr uintptr_t gicdPhysicalAddress = platform::GicdPhysicalAddress;

                static bool ValidateGicdRegisterAccess(size_t offset, size_t sz);

                // The virtual GIC of the guest whose virtual CPU is loaded on the current core
                static VirtualGic &GetCurrent();

                // Sets up the GIC virtual interface of the current core. To be called on every core.
                static void InitializeCpuInterface();

                static CpuInterfaceState GetResetCpuInterfaceState();

            public:
                // Boot core only
                void Initialize(Guest *guest);

                void WriteGicdRegister(u32 val, size_t offset, size_t sz);
                u32 ReadGicdRegister(size_t offset, size_t sz);

                // The functions below take the irq manager's lock themselves (it is recursive).

                // Reflects what the guest did with its interrupts and gives it new ones.
                // Only for the guest loaded on the current core.
                void UpdateState();

                // Makes a physical interrupt pending for the guest's virtual CPU of the current core
                void EnqueuePhysicalIrq(u32 id);

                // Whether the interrupt is on its way to, or being handled by, the given virtual CPU.
                // For the physical interrupts we forward, this is when the physical interrupt is kept active.
                bool IsInterruptPendingOrActive(u32 coreId, u32 id);

                // Whether the given virtual CPU has an interrupt it could take
                bool HasPendingInterrupt(u32 coreId);

                // Context switch of the virtual interface of the current core. After saving, the list
                // registers only hold the interrupts the guest is in the middle of handling.
                void SaveCpuInterface(CpuInterfaceState &state);
                void LoadCpuInterface(const CpuInterfaceState &state);

                // Forgets everything about the interrupts of a virtual CPU which is being powered off.
                // To be called on that virtual CPU's core.
                void ResetCpuInterface(u32 coreId);
    };
}
