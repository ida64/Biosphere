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
#include "hvisor_synchronization.hpp"

namespace ams::hvisor {

    /*
        Output-only console for the guests which aren't given a real UART.

        To the guest, it looks like the transmit side of a PL011 which is always ready, and like the debug
        communications channel (see the system register traps). What the guest writes ends up, line by line
        and prefixed with the guest's number, in the hypervisor's log (which the primary guest can read back,
        see hvisor_debug_log.hpp).
    */
    class VirtualConsole final {
        NON_COPYABLE(VirtualConsole);
        NON_MOVEABLE(VirtualConsole);
        private:
            static constexpr size_t maxLineLength = 160;

            // PL011 register offsets
            static constexpr size_t dataRegisterOffset = 0x00;
            static constexpr size_t flagRegisterOffset = 0x18;

            // Flag register: transmit FIFO empty, receive FIFO empty
            static constexpr u32 flagRegisterValue = BIT(7) | BIT(4);

        private:
            Spinlock m_lock{};
            u32 m_guestId = 0;
            size_t m_lineLength = 0;
            std::array<char, maxLineLength + 1> m_line{};

        private:
            void Flush();

        public:
            constexpr VirtualConsole() = default;

            void Initialize(u32 guestId);

            // Registers we don't implement read as zero and ignore writes.
            u32 ReadRegister(size_t offset) const
            {
                return offset == flagRegisterOffset ? flagRegisterValue : 0;
            }

            void WriteRegister(size_t offset, u32 value)
            {
                if (offset == dataRegisterOffset) {
                    Write(static_cast<char>(value & 0xFF));
                }
            }

            void Write(char c);
    };
}
