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

/* Minimal EL1 test guest for Thermosphère. Entered with the MMU off, x0 = argument; turns it on (see guestEnableMmu). */

#define STACK_SIZE_SHIFT    14

.section    .text.start, "ax", %progbits
.global     _start
.type       _start, %function
_start:
    msr     daifset, #0xF
    mov     x19, x0

    // One stack per core
    mrs     x20, mpidr_el1
    and     x20, x20, #0xFF
    adrp    x1, __stacks_end__
    add     x1, x1, #:lo12:__stacks_end__
    sub     x1, x1, x20, lsl #STACK_SIZE_SHIFT
    mov     sp, x1

    adrp    x1, g_vectors
    add     x1, x1, #:lo12:g_vectors
    msr     vbar_el1, x1
    isb

    // Only the boot core clears the BSS
    cbnz    x20, 2f
    adrp    x1, __bss_start__
    add     x1, x1, #:lo12:__bss_start__
    adrp    x2, __bss_end__
    add     x2, x2, #:lo12:__bss_end__
1:
    cmp     x1, x2
    b.hs    2f
    str     xzr, [x1], #8
    b       1b
2:
    // Before anything else (atomics, in particular), as any kernel would: see guestEnableMmu
    mov     w0, w20
    bl      guestEnableMmu

    mov     w0, w20
    mov     x1, x19
    bl      guestMain
3:
    wfi
    b       3b

.macro      VECTOR label
    .align  7
    b       \label
.endm

.section    .text.vectors, "ax", %progbits
.align      11
.global     g_vectors
g_vectors:
    VECTOR  _badException       // Synchronous, current EL, SP0
    VECTOR  _badException       // IRQ
    VECTOR  _badException       // FIQ
    VECTOR  _badException       // SError
    VECTOR  _badException       // Synchronous, current EL, SPx
    VECTOR  _irq                // IRQ
    VECTOR  _badException       // FIQ
    VECTOR  _badException       // SError
    VECTOR  _badException       // Lower EL, A64 (x4)
    VECTOR  _badException
    VECTOR  _badException
    VECTOR  _badException
    VECTOR  _badException       // Lower EL, A32 (x4)
    VECTOR  _badException
    VECTOR  _badException
    VECTOR  _badException

_irq:
    sub     sp, sp, #0xB0
    stp     x0, x1, [sp, #0x00]
    stp     x2, x3, [sp, #0x10]
    stp     x4, x5, [sp, #0x20]
    stp     x6, x7, [sp, #0x30]
    stp     x8, x9, [sp, #0x40]
    stp     x10, x11, [sp, #0x50]
    stp     x12, x13, [sp, #0x60]
    stp     x14, x15, [sp, #0x70]
    stp     x16, x17, [sp, #0x80]
    stp     x18, x30, [sp, #0x90]
    mrs     x0, elr_el1
    mrs     x1, spsr_el1
    stp     x0, x1, [sp, #0xA0]

    bl      guestHandleIrq

    ldp     x0, x1, [sp, #0xA0]
    msr     elr_el1, x0
    msr     spsr_el1, x1
    ldp     x0, x1, [sp, #0x00]
    ldp     x2, x3, [sp, #0x10]
    ldp     x4, x5, [sp, #0x20]
    ldp     x6, x7, [sp, #0x30]
    ldp     x8, x9, [sp, #0x40]
    ldp     x10, x11, [sp, #0x50]
    ldp     x12, x13, [sp, #0x60]
    ldp     x14, x15, [sp, #0x70]
    ldp     x16, x17, [sp, #0x80]
    ldp     x18, x30, [sp, #0x90]
    add     sp, sp, #0xB0
    eret

_badException:
    mrs     x0, esr_el1
    mrs     x1, elr_el1
    mrs     x2, far_el1
    bl      guestHandleBadException
1:
    wfi
    b       1b

/*
 * FP/SIMD helpers for the context isolation test. The rest of the guest is built without FP/SIMD.
 * Only the low 64 bits of each register are used.
 */
.arch       armv8-a+fp+simd

// void fpFill(uint64_t seed): sets register N to seed + N
.section    .text.fpFill, "ax", %progbits
.global     fpFill
.type       fpFill, %function
fpFill:
    .irp    n, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31
    fmov    d\n, x0
    add     x0, x0, #1
    .endr
    ret

// uint64_t fpCheck(uint64_t seed): returns how many registers don't hold what fpFill put there
.section    .text.fpCheck, "ax", %progbits
.global     fpCheck
.type       fpCheck, %function
fpCheck:
    mov     x2, #0
    .irp    n, 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27, 28, 29, 30, 31
    fmov    x1, d\n
    cmp     x1, x0
    cinc    x2, x2, ne
    add     x0, x0, #1
    .endr
    mov     x0, x2
    ret
