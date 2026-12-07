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

#include "hvisor_virtual_console.hpp"

namespace ams::hvisor {

    void VirtualConsole::Initialize(u32 guestId)
    {
        m_guestId = guestId;
        m_lineLength = 0;
    }

    void VirtualConsole::Flush()
    {
        m_line[m_lineLength] = '\0';

        // Note: this goes through the function and not the DEBUG macro on purpose,
        // the guest's console has to work in builds without debug output too.
        DebugLog("[guest %u] %s\n", m_guestId, m_line.data());

        m_lineLength = 0;
    }

    void VirtualConsole::Write(char c)
    {
        // The virtual CPUs of the guest can write concurrently
        std::scoped_lock lk{m_lock};

        if (c == '\n') {
            Flush();
        } else if (c != '\r') {
            m_line[m_lineLength++] = c;
            if (m_lineLength == maxLineLength) {
                Flush();
            }
        }
    }

}
