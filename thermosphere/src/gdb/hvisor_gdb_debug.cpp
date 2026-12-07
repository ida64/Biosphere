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

/*
*   This file is part of Luma3DS.
*   Copyright (C) 2016-2019 Aurora Wright, TuxSH
*
*   SPDX-License-Identifier: (MIT OR GPL-2.0-or-later)
*/

#include <cstdio>
#include <cstring>

#include "hvisor_gdb_defines_internal.hpp"
#include "hvisor_gdb_packet_data.hpp"
#include "hvisor_gdb_thread.hpp"

#include "../hvisor_core_context.hpp"
#include "../hvisor_exception_stack_frame.hpp"
#include "../hvisor_watchpoint_manager.hpp"
#include "../cpu/hvisor_cpu_interrupt_mask_guard.hpp"

namespace {

    // GDB signal numbers (independent from the host's)
    constexpr int gdbSignalTrap = 5;

}

namespace ams::hvisor::gdb {

    bool Context::PreprocessDebugEvent(DebugEventInfo *info)
    {
        cpu::InterruptMaskGuard mg{};
        bool shouldSignal;

        switch (info->type) {
            case DebugEventInfo::CoreOn: {
                shouldSignal = m_catchThreadEvents;
                if (!info->preprocessed) {
                    m_attachedCoreList |= BIT(info->coreId);
                }
                break;
            }
            case DebugEventInfo::CoreOff: {
                if (!info->preprocessed) {
                    u32 newLst = m_attachedCoreList & ~BIT(info->coreId);
                    if (m_selectedCoreId == info->coreId && newLst != 0) {
                        m_selectedCoreId = __builtin_ctz(newLst);
                        MigrateRxIrq(m_selectedCoreId);
                    }
                    m_attachedCoreList = newLst;
                    shouldSignal = m_catchThreadEvents || newLst == 0;
                } else {
                    shouldSignal = m_catchThreadEvents || m_attachedCoreList == 0;
                }
                break;
            }

            default:
                shouldSignal = true;
                break;
        }

        info->preprocessed = true;
        return shouldSignal;
    }

    size_t Context::ParseExceptionFrame(char *out, const DebugEventInfo *info, int sig)
    {
        u32 coreId = info->coreId;
        ExceptionStackFrame *frame = info->frame;

        int n = std::sprintf(out, "T%02xthread:%x;core:%x;", sig, 1 + coreId, coreId);

        // Dump the GPRs & sp & pc & cpsr (cpsr is 32-bit in the xml desc)
        // For performance reasons, we don't include the FPU registers here
        for (u32 i = 0; i < 31; i++) {
            n += std::sprintf(out + n, "%x:%016lx;", i, __builtin_bswap64(frame->ReadRegister(i)));
        }

        n += std::sprintf(
            out + n,
            "1f:%016lx;20:%016lx;21:%08x;",
            __builtin_bswap64(frame->GetSpRef()),
            __builtin_bswap64(frame->elr_el2),
            __builtin_bswap32(static_cast<u32>(frame->spsr_el2))
        );

        return static_cast<size_t>(n);
    }

    int Context::SendStopReply(const DebugEventInfo *info, bool asNotification)
    {
        char *buf = GetInPlaceOutputBuffer();
        size_t n = 0;
        bool invalid = false;

        if (asNotification) {
            n += std::sprintf(buf, "Stopped:");
        }

        // Even if the info is invalid:
        m_lastDebugEvent = info;
        m_sentDebugEventCoreList |= BIT(info->coreId);

        switch (info->type) {
            case DebugEventInfo::DebuggerBreak: {
                n += ParseExceptionFrame(buf + n, info, 0);
                break;
            }

            case DebugEventInfo::CoreOn: {
                if (m_catchThreadEvents) {
                    n += ParseExceptionFrame(buf + n, info, gdbSignalTrap);
                    n += std::sprintf(buf + n, "create:;");
                } else {
                    invalid = true;
                }
                break;
            }

            case DebugEventInfo::CoreOff: {
                if (m_attachedCoreList == 0) {
                    // All cores have exited, must report an exit
                    m_processExited = true;
                    m_processEnded = true;
                    n += std::sprintf(buf + n, "W00");
                } else if (m_catchThreadEvents) {
                    n += std::sprintf(buf + n, "w0;%x", info->coreId + 1);
                } else {
                    invalid = true;
                }
                break;
            }

            case DebugEventInfo::Exit: {
                // exited (no error / unhandled exception), SIGTERM (process terminated) * 2
                n += std::sprintf(buf + n, "%s", m_processExited ? "W00" : "X0f");
                break;
            }

            case DebugEventInfo::Exception: {
                // Aside from stage 2 translation faults and other pre-handled exceptions,
                // the only notable exceptions we get are stop point/single step events from the debugee (basically classes 0x3x)
                switch (info->frame->esr_el2.ec) {
                    case cpu::ExceptionSyndromeRegister::BreakpointLowerEl: {
                        n += ParseExceptionFrame(buf + n, info, gdbSignalTrap);
                        n += std::sprintf(buf + n, "hwbreak:;");
                        break;
                    }

                    case cpu::ExceptionSyndromeRegister::WatchpointLowerEl: {
                        static constexpr const char *kinds[] = { "", "r", "", "a" };
                        // Note: exception info doesn't provide us with the access size. Use 1.
                        bool wnr = (info->frame->esr_el2.iss & BIT(6)) != 0;
                        auto dr = wnr ? cpu::DebugRegisterPair::Store : cpu::DebugRegisterPair::Load;
                        auto cr = WatchpointManager::GetInstance().RetrieveWatchpointConfig(info->frame->far_el2, dr).cr;
                        if (!cr.enabled) {
                            invalid = true;
                            DEBUG("GDB: oops, unhandled watchpoint for core id %u, far=%016lx\n", info->coreId, info->frame->far_el2);
                        } else {
                            n += ParseExceptionFrame(buf + n, info, gdbSignalTrap);
                            n += std::sprintf(buf + n, "%swatch:%016lx;", kinds[cr.lsc], info->frame->far_el2);
                        }
                        break;
                    }

                    case cpu::ExceptionSyndromeRegister::SoftwareStepLowerEl: {
                        n += ParseExceptionFrame(buf + n, info, gdbSignalTrap);
                        break;
                    }

                    // Note: we don't really support 32-bit sw breakpoints, we'll still report them
                    // if the guest has inserted some of them manually...
                    case cpu::ExceptionSyndromeRegister::SoftwareBreakpointA64:
                    case cpu::ExceptionSyndromeRegister::SoftwareBreakpointA32: {
                        n += ParseExceptionFrame(buf + n, info, gdbSignalTrap);
                        n += std::sprintf(buf + n, "swbreak:;");
                        break;
                    }

                    default: {
                        invalid = true;
                        DEBUG("GDB: oops, unhandled exception for core id %u\n", info->coreId);
                        break;
                    }
                }
                break;
            }

            case DebugEventInfo::OutputString: {
                if (!m_nonStop) {
                    uintptr_t addr = info->outputString.address;
                    size_t remaining = info->outputString.size;
                    size_t sent = 0;
                    int total = 0;
                    while (remaining > 0) {
                        size_t pending = std::min<size_t>((GDB_BUF_LEN - 1) / 2, remaining);

                        int res = SendMemory(addr + sent, pending, "O");
                        if (res < 0 || static_cast<size_t>(res) != 5 + 2 * pending) {
                            break;
                        }

                        sent += pending;
                        remaining -= pending;
                        total += res;
                    }

                    return total;
                } else {
                    invalid = true;
                }
                break;
            }

            default: {
                invalid = true;
                DEBUG("GDB: unknown exception type %u, core id %u\n", static_cast<u32>(info->type), info->coreId);
                break;
            }
        }

        if (invalid) {
            return 0;
        } else if (asNotification) {
            return SendNotificationPacket(std::string_view{buf, n});
        } else {
            return SendPacket(std::string_view{buf, n});
        }
    }

    /*
        Non-stop mode:
            -> %Stop:<info>
            <- $vStopped
            -> $<info>
            <- vStopped, etc.
            -> $OK
        If we're the first to try to send a notification, send it.
        Otherwise don't, the core which will handle the GDB packets then will see the changes.

        GDB can also send the "?" packet. This aborts the current notfication/vStopped sequence,
        and asks to resend the events for each stopped core, no matter if already sent before.

        Full-stop mode (default):

        If we lose the race, we have to wait until we're continued to send the remaining events...
    */

    int Context::TrySignalDebugEvent(DebugEventInfo *info)
    {
        int ret = 0;
        auto &dbgMgr = DebugManager::GetInstance();

        // Acquire the gdb lock/disable rx irq. We most likely block here.
        Acquire();

        // Need to put it here otherwise core on/off would never be seen
        bool shouldSignal = PreprocessDebugEvent(info);

        // Are we still paused & has the packet not been handled & are we allowed to send on our own?
        if (shouldSignal && !m_sendOwnDebugEventDisallowed && !info->handled && dbgMgr.IsCorePaused(info->coreId)) {
            info->handled = true;

            // Full-stop mode: stop other cores
            if (!m_nonStop) {
                dbgMgr.PauseCores(m_attachedCoreList & ~BIT(info->coreId));
            }

            m_sendOwnDebugEventDisallowed = true;
            ret = SendStopReply(info, m_nonStop);
        }

        if (!shouldSignal) {
            dbgMgr.ContinueCores(BIT(currentCoreCtx->GetCoreId()));
        }

        Release();

        return ret;
    }

    void Context::BreakAllCores()
    {
        auto &dbgMgr = DebugManager::GetInstance();
        dbgMgr.BreakCores(m_attachedCoreList);

        if (!m_nonStop) {
            // Full-stop: mark everything but the current core's event as handled
            u32 rem = m_attachedCoreList & ~BIT(currentCoreCtx->GetCoreId());
            for (int coreId: BitsOf{rem}) {
                DebugEventInfo *info = dbgMgr.GetDebugEvent(coreId);
                info->handled = true;
                info->preprocessed = true;
            }
        }
    }

    GDB_DEFINE_VERBOSE_HANDLER(Stopped)
    {
        auto &dbgMgr = DebugManager::GetInstance();
        u32 coreList = dbgMgr.GetPausedCoreList() & m_attachedCoreList;
        u32 remaining = coreList & ~m_sentDebugEventCoreList;

        // Ack
        if (m_lastDebugEvent != nullptr) {
            m_acknowledgedDebugEventCoreList |= BIT(m_lastDebugEvent->coreId);
        }

        for (int coreId: BitsOf{remaining}) {
            // Send one more debug event (marking it as handled)
            DebugEventInfo *info = dbgMgr.GetDebugEvent(coreId);
            if (PreprocessDebugEvent(info)) {
                m_sendOwnDebugEventDisallowed = true;
                return SendStopReply(info, false);
            }
        }

        // vStopped sequence finished
        m_sendOwnDebugEventDisallowed = false;
        return ReplyOk();
    }

    GDB_DEFINE_HANDLER(GetStopReason)
    {
        GDB_CHECK_NO_CMD_DATA();

        if (!m_nonStop) {
            // Full-stop:
            return SendStopReply(m_lastDebugEvent, false);
        } else {
            // Non-stop, start new vStopped sequence
            m_sentDebugEventCoreList = 0;
            m_acknowledgedDebugEventCoreList = 0;
            m_lastDebugEvent = nullptr;
            m_sendOwnDebugEventDisallowed = true;
            return GDB_VERBOSE_HANDLER(Stopped)();
        }
    }

    GDB_DEFINE_HANDLER(Detach)
    {
        m_state = State::Detaching;
        return ReplyOk();
    }

    GDB_DEFINE_HANDLER(Kill)
    {
        m_state = State::Detaching;
        return 0;
    }

    GDB_DEFINE_VERBOSE_HANDLER(CtrlC)
    {
        int ret = ReplyOk();
        BreakAllCores();
        return ret;
    }

    GDB_DEFINE_HANDLER(ContinueOrStepDeprecated)
    {
        char cmd = m_commandLetter;
        bool hasAddr;

        // This deprecated command should not be permitted in non-stop mode
        /*if (m_nonStop) {
            return ReplyErrno(EPERM);
        }*/

        if (cmd == 'C' || cmd == 'S') {
            // Check the presence of the two-digit signature, even if we ignore it.
            if (!DecodeHexByte(m_commandData)) {
                return ReplyErrno(EILSEQ);
            }
            m_commandData.remove_prefix(2);

            // Check: [;addr] or [nothing]
            if (!m_commandData.empty() && m_commandData[0] != ';') {
                return ReplyErrno(EILSEQ);
            }

            hasAddr = !m_commandData.empty();
        } else {
            // 'c', 's'
            hasAddr = !m_commandData.empty();
        }

        // Only support the simplest form, with no address
        // Only degenerate clients will use ;addr, anyway (and the packets are deprecated in favor
        // of vCont anyway)
        if (hasAddr) {
            return ReplyErrno(ENOSYS);
        }

        auto &dbgMgr = DebugManager::GetInstance();
        u32 coreList = m_selectedCoreIdForContinuing == -1 ? m_attachedCoreList : BIT(m_selectedCoreIdForContinuing);
        u32 ssMask = (cmd == 's' || cmd == 'S') ? coreList : 0;

        for (int coreId: BitsOf{ssMask}) {
            dbgMgr.SetSteppingRange(coreId, 0, 0);
        }

        u32 mask = m_acknowledgedDebugEventCoreList;
        dbgMgr.SetSingleStepCoreList(ssMask & mask);
        dbgMgr.UnpauseCores(coreList & mask);
        return 0;
    }

    GDB_DEFINE_VERBOSE_HANDLER(Continue)
    {
        u32 parsedCoreList = 0;
        u32 continueCoreList = 0;
        u32 stepCoreList = 0;
        u32 stopCoreList = 0;

        auto &dbgMgr = DebugManager::GetInstance();

        // vCont[;action[:thread-id]]...
        std::string_view remaining = m_commandData;
        bool lastCmd = false;

        while (!lastCmd) {
            u32 curMask = 0;

            // It it always fine if we set the single-stepping range to 0,0 by default
            // Because the fields we set are the shadow fields copied to the real fields after debug unpause
            uintptr_t ssStartAddr = 0;
            uintptr_t ssEndAddr = 0;

            // Locate next command
            std::string_view cmd = remaining;
            size_t nextCmdPos = remaining.find(';');
            if (nextCmdPos != std::string_view::npos) {
                cmd = std::string_view{remaining.data(), nextCmdPos};
                remaining.remove_prefix(nextCmdPos + 1);
            } else {
                lastCmd = true;
            }

            // Locate thread-id part, parse thread id
            size_t threadIdPos = cmd.find(':');
            if (threadIdPos == std::string_view::npos) {
                // Default action...
                curMask = m_attachedCoreList;
            } else {
                std::string_view threadIdPart = cmd;
                threadIdPart.remove_prefix(threadIdPos + 1);
                cmd = std::string_view{cmd.data(), threadIdPos};

                auto coreIdOpt = ParseConvertExactlyOneTid(threadIdPart);
                if (!coreIdOpt) {
                    return ReplyErrno(EILSEQ);
                }

                int coreId = *coreIdOpt;
                curMask = coreId == -1 ? m_attachedCoreList : BIT(coreId) & m_attachedCoreList;
            }

            if (cmd.empty()) {
                return ReplyErrno(EILSEQ);
            }

            // Parse the command itself
            // Note that we may already have handled that thread in a previous command
            curMask &= ~parsedCoreList;
            size_t cmdSize;
            switch (cmd[0]) {
                case 'S':
                case 'C': {
                    // Check the presence of the two-digit signature, even if we ignore it.
                    std::string_view sig = cmd;
                    sig.remove_prefix(1);
                    if (!DecodeHexByte(sig)) {
                        return ReplyErrno(EILSEQ);
                    }
                    stepCoreList |= cmd[0] == 'S' ? curMask : 0;
                    continueCoreList |= curMask;
                    cmdSize = 3;
                    break;
                }
                case 's':
                    stepCoreList |= curMask;
                    continueCoreList |= curMask;
                    cmdSize = 1;
                    break;
                case 'c':
                    continueCoreList |= curMask;
                    cmdSize = 1;
                    break;
                case 't':
                    stopCoreList |= curMask;
                    cmdSize = 1;
                    break;
                case 'r': {
                    // Range step
                    std::string_view range = cmd;
                    range.remove_prefix(1);
                    auto [nread, startAddr, endAddr] = ParseHexIntegerList<2>(range);
                    if (nread == 0) {
                        return ReplyErrno(EILSEQ);
                    }

                    ssStartAddr = startAddr;
                    ssEndAddr = endAddr;
                    stepCoreList |= curMask;
                    continueCoreList |= curMask;
                    cmdSize = 1 + nread;
                    break;
                }

                default:
                    return ReplyErrno(EILSEQ);
            }

            if (cmd.size() != cmdSize) {
                // We've got garbage data...
                return ReplyErrno(EILSEQ);
            }

            for (int t: BitsOf{curMask}) {
                // Set/unset stepping range for all threads affected by this command
                dbgMgr.SetSteppingRange(t, ssStartAddr, ssEndAddr);
            }

            parsedCoreList |= curMask;
        }

        // "Note: In non-stop mode, a thread is considered running until GDB acknowledges
        // an asynchronous stop notification for it with the ‘vStopped’ packet (see Remote Non-Stop)."
        u32 mask;
        if (m_nonStop) {
            mask = m_acknowledgedDebugEventCoreList;
        } else {
            mask = m_attachedCoreList;
            m_sendOwnDebugEventDisallowed = (continueCoreList & mask) == 0;
        }

        dbgMgr.SetSingleStepCoreList(stepCoreList & mask);
        dbgMgr.BreakCores(stopCoreList & ~mask);
        dbgMgr.ContinueCores(continueCoreList & mask);

        return 0;
    }

    GDB_DEFINE_HANDLER(HioReply)
    {
        // Host I/O is not supported
        return 0;
    }

}
