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

namespace ams::hvisor {

    /* Range over the positions of the set bits of an integer, lowest first: for (int pos: BitsOf{mask}). */
    template<typename T>
    class BitsOf {
        private:
            static_assert(std::is_integral_v<T>);

            static constexpr ALWAYS_INLINE int GetLsbPos(T v) {
                return __builtin_ctzll(static_cast<u64>(v));
            }

            T m_value;
        public:
            constexpr ALWAYS_INLINE BitsOf(T value = T(0u)) : m_value(value) { /* ... */ }

            constexpr ALWAYS_INLINE bool operator==(const BitsOf &other) const { return m_value == other.m_value; }
            constexpr ALWAYS_INLINE bool operator!=(const BitsOf &other) const { return m_value != other.m_value; }

            constexpr ALWAYS_INLINE int operator*() const { return GetLsbPos(m_value); }

            constexpr ALWAYS_INLINE BitsOf &operator++() {
                m_value &= static_cast<T>(m_value - 1);
                return *this;
            }

            constexpr ALWAYS_INLINE BitsOf operator++(int) {
                BitsOf ret(m_value);
                ++(*this);
                return ret;
            }

            constexpr ALWAYS_INLINE BitsOf begin() const { return *this; }
            constexpr ALWAYS_INLINE BitsOf end() const { return BitsOf(T(0u)); }
    };

    template<typename T> BitsOf(T) -> BitsOf<T>;

}
