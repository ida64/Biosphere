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

namespace ams::hvisor {

    void DebugLogInitialize();
    void DebugLogRaw(const char *str);

    /* Formatted output is truncated to an internal buffer; see hvisor_debug_log.cpp. */
    int DebugLog(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

    /* Reading back the end of the log (it is kept in memory, see hvisor_debug_log.cpp): */
    constexpr inline size_t DebugLogChunkSize = 8;

    /* How many characters were written so far (the position of the next one) */
    u64 DebugLogGetWrittenSize();

    /* The characters at [DebugLogChunkSize * index, DebugLogChunkSize * (index + 1)), the first one in the least */
    /* significant byte, 0s for those not written yet; nothing if none of them was written yet, or if they've been */
    /* overwritten since. */
    std::optional<u64> DebugLogReadChunk(u64 index);

}

#ifndef NDEBUG
#define DEBUG(...)      ::ams::hvisor::DebugLog(__VA_ARGS__)
#define DEBUGRAW(str)   ::ams::hvisor::DebugLogRaw(str)
#else
#define DEBUG(...)      static_cast<void>(0)
#define DEBUGRAW(str)   static_cast<void>(0)
#endif
