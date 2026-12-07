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

#include "hvisor_gdb_defines_internal.hpp"
#include "hvisor_gdb_packet_data.hpp"

#include "../hvisor_exception_stack_frame.hpp"
#include "../hvisor_fpu_register_cache.hpp"

namespace {

    // GDB register numbers, see the target xml: x0-x30, sp, pc, cpsr, v0-v31, fpsr, fpcr
    constexpr unsigned long gdbRegSp    = 31;
    constexpr unsigned long gdbRegPc    = 32;
    constexpr unsigned long gdbRegCpsr  = 33;
    constexpr unsigned long gdbRegV0    = 34;
    constexpr unsigned long gdbRegFpsr  = gdbRegV0 + 32;
    constexpr unsigned long gdbRegFpcr  = gdbRegFpsr + 1;
    constexpr unsigned long gdbNumRegs  = gdbRegFpcr + 1;

    constexpr bool IsFpuRegister(unsigned long id)
    {
        return id >= gdbRegV0;
    }

    auto GetRegisterPointerAndSize(unsigned long id, ams::hvisor::ExceptionStackFrame *frame, ams::hvisor::FpuRegisterCache::Storage &fpuRegStorage)
    {
        void *outPtr = nullptr;
        size_t outSz = 0;

        switch (id) {
            case 0 ... 30:
                outPtr = &frame->x[id];
                outSz = 8;
                break;
            case gdbRegSp:
                outPtr = &frame->GetSpRef();
                outSz = 8;
                break;
            case gdbRegPc:
                outPtr = &frame->elr_el2;
                outSz = 8;
                break;
            case gdbRegCpsr:
                outPtr = &frame->spsr_el2;
                outSz = 4;
                break;
            case gdbRegV0 ... gdbRegFpsr - 1:
                outPtr = &fpuRegStorage.q[id - gdbRegV0];
                outSz = 16;
                break;
            case gdbRegFpsr:
                outPtr = &fpuRegStorage.fpsr;
                outSz = 4;
                break;
            case gdbRegFpcr:
                outPtr = &fpuRegStorage.fpcr;
                outSz = 4;
                break;
            default:
                __builtin_unreachable();
                break;
        }

        return std::tuple{outPtr, outSz};
    }

}

namespace ams::hvisor::gdb {

    // Note: GDB treats cpsr, fpsr, fpcr as 32-bit integers...
    GDB_DEFINE_HANDLER(ReadRegisters)
    {
        ENSURE(m_selectedCoreId == currentCoreCtx->GetCoreId());
        GDB_CHECK_NO_CMD_DATA();

        ExceptionStackFrame *frame = currentCoreCtx->GetGuestFrame();
        auto &fpuRegStorage = FpuRegisterCache::GetInstance().ReadRegisters();

        char *buf = GetInPlaceOutputBuffer();

        size_t n = 0;

        struct {
            u64 sp;
            u64 pc;
            u32 cpsr;
        } cpuSprs = {
            .sp = frame->GetSpRef(),
            .pc = frame->elr_el2,
            .cpsr = static_cast<u32>(frame->spsr_el2),
        };

        u32 fpuSprs[2] = {
            static_cast<u32>(fpuRegStorage.fpsr),
            static_cast<u32>(fpuRegStorage.fpcr),
        };

        n += EncodeHex(buf + n, frame->x, sizeof(frame->x));
        n += EncodeHex(buf + n, &cpuSprs, 8+8+4);
        n += EncodeHex(buf + n, fpuRegStorage.q, sizeof(fpuRegStorage.q));
        n += EncodeHex(buf + n, fpuSprs, sizeof(fpuSprs));

        return SendPacket(std::string_view{buf, n});
    }

    GDB_DEFINE_HANDLER(WriteRegisters)
    {
        ENSURE(m_selectedCoreId == currentCoreCtx->GetCoreId());

        ExceptionStackFrame *frame = currentCoreCtx->GetGuestFrame();

        // All the FPU registers are overwritten, no need to read them
        auto &fpuRegStorage = FpuRegisterCache::GetInstance().GetStorageRef();

        char *tmp = GetWorkBuffer();

        size_t n = 0;

        struct {
            u64 sp;
            u64 pc;
            u32 cpsr;
        } cpuSprs;

        u32 fpuSprs[2];

        struct {
            void *dst;
            size_t sz;
        } infos[4] = {
            { frame->x,         sizeof(frame->x)        },
            { &cpuSprs,         8+8+4                   },
            { fpuRegStorage.q,  sizeof(fpuRegStorage.q) },
            { fpuSprs,          sizeof(fpuSprs)         },
        };

        // Parse & return on error
        for (const auto &info: infos) {
            if (m_commandData.size() < 2 * info.sz || DecodeHex(tmp + n, m_commandData.data(), 2 * info.sz) != info.sz) {
                return ReplyErrno(EILSEQ);
            }
            m_commandData.remove_prefix(2 * info.sz);
            n += info.sz;
        }

        if (!m_commandData.empty()) {
            return ReplyErrno(EILSEQ);
        }

        // Copy. Note: we don't check if cpsr (spsr_el2) was modified to return to EL2...
        n = 0;
        for (const auto &info: infos) {
            std::memcpy(info.dst, tmp + n, info.sz);
            n += info.sz;
        }

        frame->GetSpRef() = cpuSprs.sp;
        frame->elr_el2 = cpuSprs.pc;
        frame->spsr_el2 = cpuSprs.cpsr;
        fpuRegStorage.fpsr = fpuSprs[0];
        fpuRegStorage.fpcr = fpuSprs[1];
        FpuRegisterCache::GetInstance().CommitRegisters();

        return ReplyOk();
    }

    GDB_DEFINE_HANDLER(ReadRegister)
    {
        ENSURE(m_selectedCoreId == currentCoreCtx->GetCoreId());

        ExceptionStackFrame *frame = currentCoreCtx->GetGuestFrame();
        auto &fpuRegCache = FpuRegisterCache::GetInstance();

        auto [nread, gdbRegNum] = ParseHexIntegerList<1>(m_commandData);
        if (nread == 0) {
            return ReplyErrno(EILSEQ);
        }

        // Check the register number
        if (gdbRegNum >= gdbNumRegs) {
            return ReplyErrno(EINVAL);
        }

        // FPU register -- must read the FPU registers first
        auto &fpuRegStorage = IsFpuRegister(gdbRegNum) ? fpuRegCache.ReadRegisters() : fpuRegCache.GetStorageRef();

        auto [regPtr, sz] = GetRegisterPointerAndSize(gdbRegNum, frame, fpuRegStorage);
        return SendHexPacket(regPtr, sz);
    }

    GDB_DEFINE_HANDLER(WriteRegister)
    {
        ENSURE(m_selectedCoreId == currentCoreCtx->GetCoreId());

        char *tmp = GetWorkBuffer();
        ExceptionStackFrame *frame = currentCoreCtx->GetGuestFrame();
        auto &fpuRegCache = FpuRegisterCache::GetInstance();

        auto [nread, gdbRegNum] = ParseHexIntegerList<1>(m_commandData, '=');
        if (nread == 0) {
            return ReplyErrno(EILSEQ);
        }
        m_commandData.remove_prefix(nread);

        // Check the register number
        if (gdbRegNum >= gdbNumRegs) {
            return ReplyErrno(EINVAL);
        }

        // FPU register -- must read the FPU registers first, as we only write one of them
        auto &fpuRegStorage = IsFpuRegister(gdbRegNum) ? fpuRegCache.ReadRegisters() : fpuRegCache.GetStorageRef();

        auto [regPtr, sz] = GetRegisterPointerAndSize(gdbRegNum, frame, fpuRegStorage);

        // Decode, check for errors
        if (m_commandData.size() != 2 * sz || DecodeHex(tmp, m_commandData) != sz) {
            return ReplyErrno(EILSEQ);
        }

        std::memcpy(regPtr, tmp, sz);

        if (IsFpuRegister(gdbRegNum)) {
            // FPU register -- must commit the FPU registers
            fpuRegCache.CommitRegisters();
        }

        return ReplyOk();
    }

}
