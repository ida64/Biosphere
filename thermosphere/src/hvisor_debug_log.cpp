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

#include "defines.hpp"
#include "hvisor_debug_log.hpp"
#include "hvisor_synchronization.hpp"
#include "cpu/hvisor_cpu_caches.hpp"
#include "hvisor_transport_interface.hpp"
#include "util_semihosting.hpp"
#if THERMOSPHERE_SCREEN_LOG
#include "platform/tegra/hvisor_platform_tegra_screen_log.hpp"
#endif

/*
    Where the log goes:
        - QEMU: semihosting (we assume qemu was launched with -semihosting).
        - Otherwise: the UART selected by THERMOSPHERE_DEBUG_LOG_UART_ID, if defined. It has to be
          a different UART than the one used by the GDB stub.
        - Additionally, the screen if built with SCREEN_LOG=1 (Tegra only).
        - Always: the last LogRingSize characters are kept in memory, across deep sleep (it's in .bss, which
          is only cleared on coldboot), for the primary guest to read back (see DebugLogReadChunk).
*/

namespace ams::hvisor {

    namespace {

#if !defined(PLATFORM_QEMU) && defined(THERMOSPHERE_DEBUG_LOG_UART_ID)
        constinit TransportInterface *g_debugLogTransportInterface = nullptr;
#endif

        constexpr size_t LogRingSize = 0x18000; // what fits with the image (see linker.ld)
        static_assert(LogRingSize % DebugLogChunkSize == 0, "a chunk must never be split");

        constinit Spinlock g_logRingLock{};

        /*
            Not cleared on coldboot (.noinit, see linker.ld): a reboot keeps DRAM, so the previous boot's log is still
            there, before this boot's first line, if this boot's image is the same and lives at the same address. What
            is found there without the magic is garbage: the ring starts empty. Written through to DRAM (the caches
            don't survive a reset).
        */
        constexpr u64 LogRingMagic = 0x474F4C4F4D524854ul; // "THRMOLOG"
        struct LogRing {
            u64 magic;
            u64 written; // the character written n-th is at data[n % LogRingSize]
            char data[LogRingSize];
        };
        LogRing g_logRing __attribute__((section(".noinit")));

        // With the lock held
        u64 GetWritten()
        {
            return g_logRing.magic == LogRingMagic ? g_logRing.written : 0;
        }

        void WriteToRing(const char *str)
        {
            std::scoped_lock lk{g_logRingLock};
            if (g_logRing.magic != LogRingMagic) {
                g_logRing.written = 0;
                g_logRing.magic = LogRingMagic;
            }

            const u64 start = g_logRing.written;
            for (; *str != '\0'; str++) {
                g_logRing.data[g_logRing.written % LogRingSize] = *str;
                g_logRing.written++;
            }

            const size_t count = std::min<u64>(g_logRing.written - start, LogRingSize);
            const size_t first = start % LogRingSize;
            const size_t firstCount = std::min(count, LogRingSize - first);
            cpu::CleanInvalidateDataCacheRange(&g_logRing, offsetof(LogRing, data));
            cpu::CleanInvalidateDataCacheRange(g_logRing.data + first, firstCount);
            if (count > firstCount) {
                cpu::CleanInvalidateDataCacheRange(g_logRing.data, count - firstCount);
            }
        }

    }

    void DebugLogInitialize()
    {
#if !defined(PLATFORM_QEMU) && defined(THERMOSPHERE_DEBUG_LOG_UART_ID)
        g_debugLogTransportInterface = TransportInterface::Create(
            TransportInterface::Type::Uart,
            THERMOSPHERE_DEBUG_LOG_UART_ID,
            THERMOSPHERE_DEBUG_LOG_UART_FLAGS,
            nullptr,
            nullptr,
            nullptr
        );
#endif
    }

    void DebugLogRaw(const char *str)
    {
        WriteToRing(str);

#if THERMOSPHERE_SCREEN_LOG
        platform::ScreenLogWrite(str);
#endif

#if defined(PLATFORM_QEMU)
        util::SemihostingWriteString(str);
#elif defined(THERMOSPHERE_DEBUG_LOG_UART_ID)
        if (g_debugLogTransportInterface != nullptr) {
            g_debugLogTransportInterface->WriteData(str, std::strlen(str));
        }
#endif
    }

    // NOTE: the formatted string must fit in the buffer (an overflow corrupts the stack), our vsprintf doesn't bound its output.
    int DebugLog(const char *fmt, ...)
    {
        char buf[512];
        va_list args;
        va_start(args, fmt);
        int res = vsprintf(buf, fmt, args);
        va_end(args);

        DebugLogRaw(buf);

        return res;
    }

    u64 DebugLogGetWrittenSize()
    {
        std::scoped_lock lk{g_logRingLock};
        return GetWritten();
    }

    std::optional<u64> DebugLogReadChunk(u64 index)
    {
        std::scoped_lock lk{g_logRingLock};

        const u64 written = GetWritten();
        const u64 position = DebugLogChunkSize * index;
        if (position >= written || position + LogRingSize < written) {
            return {};
        }

        u64 chunk = 0;
        std::memcpy(&chunk, g_logRing.data + position % LogRingSize, std::min<u64>(DebugLogChunkSize, written - position));
        return chunk;
    }

}
