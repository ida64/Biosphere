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

#include "hvisor_guest_mailbox.hpp"
#include "hvisor_guest.hpp"
#include "hvisor_memory_map.hpp"
#include "hvisor_synchronization.hpp"
#include "platform/hvisor_platform.hpp"

namespace ams::hvisor {

#if MAX_GUEST > 1
    namespace {

        // Messages one after the other, each one preceded by its size (u32) and padded to 8 bytes
        class MessageQueue final {
            NON_COPYABLE(MessageQueue);
            NON_MOVEABLE(MessageQueue);
            private:
                // A few messages of the biggest size: we don't have much room (see the linker script)
                static constexpr size_t Capacity = 0x4000;
                static constexpr size_t SizeFieldSize = sizeof(u32);

                Spinlock m_lock{};
                u64 m_readPosition = 0;
                u64 m_writePosition = 0;
                alignas(8) u8 m_data[Capacity]{};

                static constexpr size_t GetFootprint(size_t messageSize)
                {
                    return (SizeFieldSize + messageSize + 7) & ~7ul;
                }

                void CopyIn(u64 position, const void *src, size_t size)
                {
                    const size_t offset = position % Capacity;
                    const size_t first = std::min(size, Capacity - offset);
                    std::memcpy(m_data + offset, src, first);
                    std::memcpy(m_data, static_cast<const u8 *>(src) + first, size - first);
                }

                void CopyOut(u64 position, void *dst, size_t size) const
                {
                    const size_t offset = position % Capacity;
                    const size_t first = std::min(size, Capacity - offset);
                    std::memcpy(dst, m_data + offset, first);
                    std::memcpy(static_cast<u8 *>(dst) + first, m_data, size - first);
                }

            public:
                constexpr MessageQueue() = default;

                bool Push(const void *message, size_t size)
                {
                    std::scoped_lock lk{m_lock};
                    if (Capacity - (m_writePosition - m_readPosition) < GetFootprint(size)) {
                        return false;
                    }

                    const u32 size32 = static_cast<u32>(size);
                    CopyIn(m_writePosition, &size32, SizeFieldSize);
                    CopyIn(m_writePosition + SizeFieldSize, message, size);
                    m_writePosition += GetFootprint(size);
                    return true;
                }

                // Returns the size of the message, 0 if there was none; nothing if it's too big for the buffer
                // (it then stays where it is).
                std::optional<size_t> Pop(void *buffer, size_t bufferSize)
                {
                    std::scoped_lock lk{m_lock};
                    if (m_readPosition == m_writePosition) {
                        return 0;
                    }

                    u32 size;
                    CopyOut(m_readPosition, &size, SizeFieldSize);
                    if (size > bufferSize) {
                        return {};
                    }

                    CopyOut(m_readPosition + SizeFieldSize, buffer, size);
                    m_readPosition += GetFootprint(size);
                    return size;
                }
        };

        // Kept across deep sleep, as the guests are. 0: to the primary guest, 1: to the first secondary one.
        MessageQueue g_queues[2];

        size_t GetReceivingQueueIndex(const Guest &guest)
        {
            return guest.IsPrimary() ? 0 : 1;
        }

    }

    void GuestMailbox::HandleCall(ExceptionStackFrame *frame, Guest &caller, u32 functionId)
    {
        const uintptr_t address = frame->ReadRegister(1);
        const size_t size = frame->ReadRegister(2);
        const bool isSend = functionId == SendFunctionId;

        if (!platform::AreSecondaryGuestsPresent() || caller.GetId() > 1) {
            frame->WriteRegister(0, Result_NotPresent);
            return;
        }

        // Within a page of the caller's RAM
        const bool sizeOk = isSend ? (size > 0 && size <= MaxMessageSize) : size > 0;
        const auto pa = caller.TranslateRamAddress(address, size);
        if (!sizeOk || !pa || (address & 0xFFF) + size > 0x1000) {
            frame->WriteRegister(0, Result_InvalidArgument);
            return;
        }

        // Normal memory, write-back, inner shareable, like the guests map their RAM
        constexpr u64 normalWriteBack = 0xFF;
        constexpr u64 innerShareable = 3;
        const uintptr_t va = MemoryMap::MapGuestPage(*pa & ~0xFFFul, normalWriteBack, innerShareable) + (*pa & 0xFFF);

        if (isSend) {
            const bool ok = g_queues[1 - GetReceivingQueueIndex(caller)].Push(reinterpret_cast<const void *>(va), size);
            frame->WriteRegister(0, ok ? Result_Success : Result_Full);
        } else {
            const auto received = g_queues[GetReceivingQueueIndex(caller)].Pop(reinterpret_cast<void *>(va), size);
            frame->WriteRegister(0, received ? Result_Success : Result_InvalidArgument);
            frame->WriteRegister(1, received.value_or(0));
        }

        MemoryMap::UnmapGuestPage();
    }
#else
    void GuestMailbox::HandleCall(ExceptionStackFrame *frame, Guest &, u32)
    {
        frame->WriteRegister(0, Result_NotPresent);
    }
#endif

}
