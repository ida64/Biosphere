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

#include "../asm_macros.s"

/*
 * We are built without FP/SIMD, for a reason: the FP/SIMD registers are the guest's, and the only
 * code allowed to touch them is the code which saves and restores them. Without the SIMD "cnt"
 * instruction, the compiler implements __builtin_popcount with a call to this function... and the
 * one in libgcc uses SIMD registers anyway, silently corrupting the guest's.
 *
 * This is why we don't link against libgcc at all, and why this is written in assembly (the compiler
 * recognizes most ways of counting bits written in C, and would turn them back into a call to us).
 */

// int __popcountdi2(unsigned long x)
FUNCTION __popcountdi2
    lsr     x1, x0, #1
    and     x1, x1, #0x5555555555555555
    sub     x0, x0, x1                      // 2-bit sums
    and     x1, x0, #0x3333333333333333
    lsr     x0, x0, #2
    and     x0, x0, #0x3333333333333333
    add     x0, x0, x1                      // 4-bit sums
    add     x0, x0, x0, lsr #4
    and     x0, x0, #0x0f0f0f0f0f0f0f0f     // 8-bit sums
    mov     x1, #0x0101010101010101
    mul     x0, x0, x1                      // their total ends up in the top byte
    lsr     x0, x0, #56
    ret
END_FUNCTION
