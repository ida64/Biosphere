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

// Lots of code from:
/*
*   This file is part of Luma3DS.
*   Copyright (C) 2016-2019 Aurora Wright, TuxSH
*
*   SPDX-License-Identifier: (MIT OR GPL-2.0-or-later)
*/

#include "hvisor_gdb_defines_internal.hpp"
#include "hvisor_gdb_packet_data.hpp"

#include "../hvisor_core_context.hpp"
#include "../hvisor_hw_breakpoint_manager.hpp"
#include "../hvisor_sw_breakpoint_manager.hpp"
#include "../hvisor_watchpoint_manager.hpp"
#include "../hvisor_fpu_register_cache.hpp"

namespace {

    TEMPORARY char g_gdbWorkBuffer[GDB_WORK_BUF_LEN];
    TEMPORARY char g_gdbBuffer[GDB_BUF_LEN + 4 + 1];

}

namespace ams::hvisor::gdb {

    Context Context::instance{};

    size_t Context::ReceiveDataCallback(TransportInterface &, void *ctx)
    {
        // -1 (error) becomes SIZE_MAX, see ProcessDataCallback
        return static_cast<size_t>(static_cast<Context *>(ctx)->ReceivePacket());
    }

    void Context::ProcessDataCallback(TransportInterface &iface, void *ctx, size_t dataSize)
    {
        Context &self = *static_cast<Context *>(ctx);

        if (dataSize == static_cast<size_t>(-1)) {
            // Not sure if GDB has something to forcefully close connections over UART...
            char c = '\x04'; // ctrl-D
            iface.WriteData(&c, 1);
            self.Disconnect();
            return;
        }

        if (self.ProcessPacket() == -1) {
            self.Disconnect();
        }
    }

    void Context::Initialize(TransportInterface::Type ifaceType, u32 ifaceId, u32 ifaceFlags)
    {
        m_workBuffer = g_gdbWorkBuffer;
        m_buffer = g_gdbBuffer;
        m_transportInterface = TransportInterface::Create(
            ifaceType,
            ifaceId,
            ifaceFlags,
            ReceiveDataCallback,
            ProcessDataCallback,
            this
        );
    }

    void Context::Attach()
    {
        // TODO: move the debug traps enable here?
        auto &dbgMgr = DebugManager::GetInstance();

        m_attachedCoreList = CoreContext::GetActiveCoreMask();

        // We're in full-stop mode at this point
        // Break cores, but don't send the debug event (it will be fetched with '?')
        // Initialize lastDebugEvent

        dbgMgr.SetReportingEnabled(true);
        m_sendOwnDebugEventDisallowed = true;

        BreakAllCores();

        DebugEventInfo *info = dbgMgr.GetDebugEvent(currentCoreCtx->GetCoreId());
        info->preprocessed = true;
        info->handled = true;
        m_lastDebugEvent = info;

        m_state = State::Attached;

        m_sendOwnDebugEventDisallowed = false;
    }

    void Context::Detach()
    {
        WatchpointManager::GetInstance().RemoveAll();
        HwBreakpointManager::GetInstance().RemoveAll();
        SwBreakpointManager::GetInstance().RemoveAll(true);

        // Reports to gdb are prevented because of "detaching" state?

        // TODO: disable debug traps

        auto &dbgMgr = DebugManager::GetInstance();
        dbgMgr.SetReportingEnabled(false);
        dbgMgr.ContinueCores(CoreContext::GetActiveCoreMask());
    }

    void Context::Disconnect()
    {
        Detach();

        // Keep the transport interface and the buffers, reset everything else
        m_state = State::Disconnected;
        m_noAckSent = false;
        m_noAck = false;
        m_nonStop = false;

        m_attachedCoreList = 0;

        m_selectedCoreId = 0;
        m_selectedCoreIdForContinuing = 0;

        m_sentDebugEventCoreList = 0;
        m_acknowledgedDebugEventCoreList = 0;

        m_sendOwnDebugEventDisallowed = false;

        m_catchThreadEvents = false;
        m_processEnded = false;
        m_processExited = false;

        m_lastDebugEvent = nullptr;

        m_targetXml = {};

        m_commandLetter = '\0';
        m_commandData = {};
        m_lastSentPacketSize = 0;
    }

    void Context::Acquire()
    {
        m_transportInterface->Acquire();
    }

    void Context::Release()
    {
        m_transportInterface->Release();
    }

    void Context::MigrateRxIrq(u32 coreId) const
    {
        FpuRegisterCache::GetInstance().CleanInvalidate();
        m_transportInterface->SetInterruptAffinity(BIT(coreId));
    }

    GDB_DEFINE_HANDLER(Unsupported)
    {
        return ReplyEmpty();
    }

#define COMMAND_CASE(letter, method) case letter: ret = GDB_HANDLER(method)(); break;

    int Context::ProcessPacket()
    {
        int ret;

        ENSURE(m_state != State::Disconnected);

        // Handle the packet...
        if (m_buffer[0] == '\x03') {
            BreakAllCores();
            ret = 0;
        } else {
            switch (m_commandLetter) {
                COMMAND_CASE('?', GetStopReason)
                //COMMAND_CASE('c', ContinueOrStepDeprecated)
                //COMMAND_CASE('C', ContinueOrStepDeprecated)
                COMMAND_CASE('D', Detach)
                COMMAND_CASE('F', HioReply)
                COMMAND_CASE('g', ReadRegisters)
                COMMAND_CASE('G', WriteRegisters)
                COMMAND_CASE('H', SetThreadId)
                COMMAND_CASE('k', Kill)
                COMMAND_CASE('m', ReadMemory)
                COMMAND_CASE('M', WriteMemory)
                COMMAND_CASE('p', ReadRegister)
                COMMAND_CASE('P', WriteRegister)
                COMMAND_CASE('q', Query)
                COMMAND_CASE('Q', Query)
                //COMMAND_CASE('s', ContinueOrStepDeprecated)
                //COMMAND_CASE('S', ContinueOrStepDeprecated)
                COMMAND_CASE('T', IsThreadAlive)
                COMMAND_CASE('v', VerboseCommand)
                COMMAND_CASE('X', WriteMemoryRaw)
                COMMAND_CASE('z', ToggleStopPoint)
                COMMAND_CASE('Z', ToggleStopPoint)

                default:
                    ret = HandleUnsupported();
                    break;
            }
        }

        // State changes...
        if (m_state == State::Detaching) {
            return -1;
        }

        return ret;
    }

#undef COMMAND_CASE

}
