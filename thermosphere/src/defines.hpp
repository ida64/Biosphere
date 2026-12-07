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

#include <vapours/common.hpp>
#include <vapours/assert.hpp>
#include <vapours/util/util_bitutil.hpp>

#include <optional>
#include <string_view>

#include "preprocessor.h"
#include "hvisor_bits_of.hpp"
#include "hvisor_debug_log.hpp"

/* Data that does not need to survive a warmboot; lives outside of the loaded image. */
#define TEMPORARY __attribute__((section(".tempbss")))

#define SINGLETON(cl) \
    NON_COPYABLE(cl);\
    NON_MOVEABLE(cl);\
    private:\
        static cl instance;\
    public:\
        static cl &GetInstance() { return instance; }

#define SINGLETON_WITH_ATTRS(cl, attrs) \
    NON_COPYABLE(cl);\
    NON_MOVEABLE(cl);\
    private:\
        attrs static cl instance;\
    public:\
        static cl &GetInstance() { return instance; }

namespace ams::hvisor {

    NORETURN void Panic();

    /* Out-of-line so that the macros below can be used before CoreContext is defined. */
    u32 GetCurrentCoreId();

}

#define PANIC(...) do { DEBUG(__VA_ARGS__); ::ams::hvisor::Panic(); } while (false)

/*
    Note: ##__VA_ARGS__ removing the comma if __VA_ARGS__ is empty is a GCC extension.
    Note: AMS_UNLIKELY is deliberately not used: its statement expression holding a double makes
    GCC 15 crash (internal compiler error) in some functions when building with -mgeneral-regs-only.
*/
#define ENSURE2(expr, msg, ...)\
    do {\
        if (__builtin_expect(!(expr), 0)) {\
            PANIC("EL2 [core %u]: " __FILE__ ":" STRINGIZE(__LINE__) ": " msg, ::ams::hvisor::GetCurrentCoreId(), ##__VA_ARGS__);\
        }\
    } while (false)

#define ENSURE(expr) ENSURE2(expr, #expr "\n")
