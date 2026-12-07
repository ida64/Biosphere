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

#include "hvisor_transport_interface.hpp"
#include "hvisor_irq_manager.hpp"
#include "cpu/hvisor_cpu_interrupt_mask_guard.hpp"
#include "platform/hvisor_platform.hpp"

namespace ams::hvisor {

    namespace {

        constexpr u32 UartBaudRate = 115200;

    }

    constinit RecursiveSpinlock TransportInterface::layerLock{};
    constinit std::array<TransportInterface, TransportInterface::maxInterfaces> TransportInterface::instances{};

    u32 TransportInterface::GetIrqId() const
    {
        switch (m_type) {
            case Type::Uart:
                return platform::GetUartIrqId(m_id);
            default:
                return GicV2Distributor::spuriousIrqId;
        }
    }

    void TransportInterface::SetRxInterruptEnabled(bool enabled) const
    {
        switch (m_type) {
            case Type::Uart:
                platform::GetUart(m_id).SetRxInterruptEnabled(enabled);
                break;
            default:
                break;
        }
    }

    TransportInterface *TransportInterface::Create(
        Type type,
        u32 id,
        u32 flags,
        ReceiveDataCallback receiveDataCallback,
        ProcessDataCallback processDataCallback,
        void *ctx
    )
    {
        cpu::InterruptMaskGuard mg{};
        std::scoped_lock lk{layerLock};

        TransportInterface *iface = nullptr;
        for (TransportInterface &candidate: instances) {
            if (candidate.m_used) {
                ENSURE(candidate.m_type != type || candidate.m_id != id);
            } else if (iface == nullptr) {
                iface = &candidate;
            }
        }
        ENSURE(iface != nullptr);

        iface->m_type = type;
        iface->m_id = id;
        iface->m_flags = flags;
        iface->m_receiveDataCallback = receiveDataCallback;
        iface->m_processDataCallback = processDataCallback;
        iface->m_ctx = ctx;

        switch (type) {
            case Type::Uart:
                platform::InitializeUart(id, UartBaudRate, flags);
                break;
            default:
                break;
        }

        // Only publish the interface once the device is usable; see FindByIrqId
        iface->m_used = true;

        if (receiveDataCallback != nullptr) {
            IrqManager::GetInstance().Register(*iface, iface->GetIrqId(), true);
        }
        iface->SetRxInterruptEnabled(receiveDataCallback != nullptr);

        return iface;
    }

    TransportInterface *TransportInterface::FindByIrqId(u32 irqId)
    {
        // Interfaces are created at boot by the boot core and never destroyed, hence no lock here.
        // This matters: this function is called with the irq manager lock held.
        for (TransportInterface &iface: instances) {
            if (iface.m_used && iface.GetIrqId() == irqId) {
                return &iface;
            }
        }

        return nullptr;
    }

    void TransportInterface::Acquire()
    {
        // Allow interrupts to be taken here if the caller allows it
        m_lock.lock();

        // We've got the lock, prevent the interrupt from being pending if there's incoming data
        cpu::InterruptMaskGuard mg{};
        SetRxInterruptEnabled(false);
    }

    void TransportInterface::Release()
    {
        u64 flags = cpu::MaskIrq();

        // See Acquire
        SetRxInterruptEnabled(m_receiveDataCallback != nullptr);

        m_lock.unlock();
        cpu::RestoreInterruptFlags(flags);
    }

    void TransportInterface::SetInterruptAffinity(u8 affinity)
    {
        cpu::InterruptMaskGuard mg{};
        std::scoped_lock lk{m_lock};
        IrqManager::GetInstance().SetInterruptAffinity(GetIrqId(), affinity);
    }

    std::optional<bool> TransportInterface::InterruptTopHalfHandler(u32 irqId, u32)
    {
        if (!m_used || m_receiveDataCallback == nullptr || irqId != GetIrqId()) {
            return {};
        }

        // The interrupt will go from active-and-pending to only active (on the GIC)
        Acquire();
        return true;
    }

    void TransportInterface::InterruptBottomHalfHandler(u32, u32)
    {
        // Receiving and processing can take a long time, let the other hypervisor interrupts through
        cpu::UnmaskIrq();

        size_t sz = m_receiveDataCallback(*this, m_ctx);
        if (sz > 0 && m_processDataCallback != nullptr) {
            m_processDataCallback(*this, m_ctx, sz);
        }

        // Avoid stack overflow, as the line will be asserted once more
        cpu::MaskIrq();
        Release();
    }

    void TransportInterface::WriteData(const void *buffer, size_t size)
    {
        switch (m_type) {
            case Type::Uart:
                platform::GetUart(m_id).WriteData(buffer, size);
                break;
            default:
                break;
        }
    }

    void TransportInterface::ReadData(void *buffer, size_t size)
    {
        switch (m_type) {
            case Type::Uart:
                platform::GetUart(m_id).ReadData(buffer, size);
                break;
            default:
                break;
        }
    }

    size_t TransportInterface::ReadDataMax(void *buffer, size_t maxSize)
    {
        switch (m_type) {
            case Type::Uart:
                return platform::GetUart(m_id).ReadDataMax(buffer, maxSize);
            default:
                return 0;
        }
    }

    size_t TransportInterface::ReadDataUntil(char *buffer, size_t maxSize, char delimiter)
    {
        switch (m_type) {
            case Type::Uart:
                return platform::GetUart(m_id).ReadDataUntil(buffer, maxSize, delimiter);
            default:
                return 0;
        }
    }

}
