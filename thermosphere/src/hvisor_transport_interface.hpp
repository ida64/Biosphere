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

namespace ams::hvisor {

    /*
        A byte stream between the hypervisor and the outside world (currently always a UART).

        Incoming data raises an interrupt: the receive callback is then called with the interface
        acquired, and returns how much data it consumed; if non-zero, the process callback follows.
    */
    class TransportInterface final : public IInterruptTask {
        public:
            enum class Type : u32 {
                Uart = 0,
            };

            using ReceiveDataCallback = size_t (*)(TransportInterface &iface, void *ctx);
            using ProcessDataCallback = void (*)(TransportInterface &iface, void *ctx, size_t dataSize);

            static constexpr size_t maxInterfaces = 4;

        private:
            static RecursiveSpinlock layerLock;
            static std::array<TransportInterface, maxInterfaces> instances;

        private:
            ReceiveDataCallback m_receiveDataCallback = nullptr;
            ProcessDataCallback m_processDataCallback = nullptr;
            void *m_ctx = nullptr;
            RecursiveSpinlock m_lock{};
            u32 m_id = 0;
            u32 m_flags = 0;
            Type m_type = Type::Uart;
            bool m_used = false;

        private:
            u32 GetIrqId() const;
            void SetRxInterruptEnabled(bool enabled) const;

        public:
            // Boot core only. The interface storage is zero-initialized, nothing else to do yet.
            static void InitializeLayer() {}

            // Creates the interface and initializes the underlying device. If receiveDataCallback
            // is not null, the receive interrupt is enabled & routed to the calling core.
            static TransportInterface *Create(
                Type type,
                u32 id,
                u32 flags,
                ReceiveDataCallback receiveDataCallback,
                ProcessDataCallback processDataCallback,
                void *ctx
            );

            static TransportInterface *FindByIrqId(u32 irqId);

        public:
            constexpr TransportInterface() = default;

            // Takes the interface lock and masks its receive interrupt (resp. the opposite)
            void Acquire();
            void Release();

            void SetInterruptAffinity(u8 affinity);

            void WriteData(const void *buffer, size_t size);
            void ReadData(void *buffer, size_t size);
            size_t ReadDataMax(void *buffer, size_t maxSize);
            size_t ReadDataUntil(char *buffer, size_t maxSize, char delimiter);

            std::optional<bool> InterruptTopHalfHandler(u32 irqId, u32 srcCore) final;
            void InterruptBottomHalfHandler(u32 irqId, u32 srcCore) final;
    };

}
