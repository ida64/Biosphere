/*
 * Copyright (c) 2019 Atmosphère-NX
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

#include "asm_macros.s"

/*
    Debugging aid, see platform/tegra/hvisor_platform_tegra_screen_log.hpp: a white square per step reached,
    in a row at the bottom left of the screen. Works with the MMU off and on (the framebuffer is identity-mapped).
    Clobbers x9-x12.
*/
.macro SCREEN_MARK step
#if THERMOSPHERE_SCREEN_LOG
    // One line of the framebuffer (768 pixels) per column of the screen, last column first
    ldr     x9, =(0xC0400000 + 4 * ((1280 - (16 + 32 * \step + 23)) * 768 + 690))
    mov     w10, #-1
    mov     x11, #24
.Lscreen_mark_column_\@:
    mov     x12, #24
.Lscreen_mark_pixel_\@:
    str     w10, [x9], #4
    subs    x12, x12, #1
    b.ne    .Lscreen_mark_pixel_\@
    add     x9, x9, #((768 - 24) * 4)
    subs    x11, x11, #1
    b.ne    .Lscreen_mark_column_\@
#endif
.endm

.section    .crt0, "ax", %progbits
.align      3
.global     _start
.type       _start, %function

_start:
    b       _start1
    b       _start2

// ams::hvisor::bootInfo, see hvisor_boot_info.hpp: what follows is patched by whoever loads us
.global _ZN3ams6hvisor8bootInfoE
_ZN3ams6hvisor8bootInfoE:
    .quad   0                               // kernelEntrypoint
    .quad   THERMOSPHERE_TEST_LOAD_ADDRESS  // loadAddress
    .quad   0                               // reservedMemoryAddress
    .quad   0                               // reservedMemorySize
    .quad   0                               // guestImageAddress
    .quad   0                               // guestImageSize
    .quad   __hypervisor_memory_size__      // requiredMemorySize
    .quad   MAX_GUEST                       // numGuests
    .quad   THERMOSPHERE_SECONDARY_GUEST_MEMORY_SIZE // secondaryGuestMemorySize
    .quad   THERMOSPHERE_DMA_WINDOW_SIZE    // dmaWindowSize
    .quad   0                               // alternateAreaSize
    .quad   0                               // alternateImageAddress
    .quad   0                               // stashSize
    .fill   24, 4, 0                        // loaderMarks

_start1:
    mov     x19, #1
    b       _startCommon
_start2:
    mov     x19, xzr
_startCommon:
    SCREEN_MARK 0
    // Disable interrupts, select sp_el0 before mmu is enabled
    mrs     x20, cntpct_el0
    msr     daifset, 0b1111
    msr     spsel, #0

    // Set sctlr_el2 ASAP to disable mmu/caching if not already done.
    mov     x1, #0x0838
    movk    x1, #0x30C5,lsl #16
    msr     sctlr_el2, x1
    dsb     sy
    isb

    // Save x0
    mov     x21, x0

    // Get core ID
    mrs     x22, mpidr_el1
    and     x22, x22, #0xFF

    SCREEN_MARK 1

    // What follows is for the boot path only: by the time other cores start, it has been done
    cbz     x19, .Lrunning_in_place

    // Are we where we are supposed to run from?
    adr     x9, _start
    adr     x10, _ZN3ams6hvisor8bootInfoE
    ldr     x11, [x10, #0x08]
    cbz     x11, .Lupdate_layout
    cmp     x11, x9
    b.eq    .Lupdate_layout

    // No: copy what was loaded of us (the rest is cleared later on) there, and start over.
    // The caches are off, and are invalidated before being turned on.
    ldr     x12, =__loaded_size__
    mov     x13, x11
.Lcopy_image:
    ldp     x14, x15, [x9], #0x10
    stp     x14, x15, [x13], #0x10
    subs    x12, x12, #0x10
    b.hi    .Lcopy_image
    ic      iallu
    dsb     sy
    isb
    mov     x0, x21
    br      x11

.Lupdate_layout:
    // The linker only knows where things are relative to one another
    adr     x10, _ZN3ams6hvisor9MemoryMap11imageLayoutE
    ldr     x12, [x10, #0x00]
    subs    x12, x9, x12
    b.eq    .Lrunning_in_place
    str     x9, [x10, #0x00]
    ldr     x13, [x10, #0x10]
    add     x13, x13, x12
    str     x13, [x10, #0x10]

.Lrunning_in_place:

    ic      iallu
    dsb     sy
    isb
    cbz     x19, 1f

    // "Boot core only" stuff:

    // Temporarily use temp end region as stack, then create the translation table
    // The stack top is also equal to the mmu table address...
    adr     x0, _ZN3ams6hvisor9MemoryMap11imageLayoutE
    ldp     x2, x3, [x0, #0x10]
    add     x1, x2, x3
    mov     sp, x1

    // Get rid of whatever the caches hold, cleaning it (it may be the dirty data of whoever ran before us)
    // ams::hvisor::cpu::CleanInvalidateDataCachesOnBoot()
    bl      _ZN3ams6hvisor3cpu31CleanInvalidateDataCachesOnBootEv

    // ams::hvisor::MemoryMap::SetupMmu(ams::hvisor::MemoryMap::LoadImageLayout const*)
    adr     x0, _ZN3ams6hvisor9MemoryMap11imageLayoutE
    bl      _ZN3ams6hvisor9MemoryMap8SetupMmuEPKNS1_15LoadImageLayoutE

    // We have just written the translation table (and used the temp region as stack) with the caches off,
    // while the caches may still hold stale copies of that memory: whoever loaded us went through it with
    // the caches on. Once the MMU is on, a stale line would be used instead of what we wrote, translation
    // table included. Drop them (and only them: the rest of the caches may hold others' dirty data).
    adr     x0, _ZN3ams6hvisor9MemoryMap11imageLayoutE
    ldp     x1, x2, [x0, #0x10]
    add     x2, x2, #0x1000
    add     x2, x1, x2
    mrs     x3, ctr_el0
    ubfx    x3, x3, #16, #4
    mov     x4, #4
    lsl     x4, x4, x3
.Linvalidate_temp:
    dc      ivac, x1
    add     x1, x1, x4
    cmp     x1, x2
    b.lo    .Linvalidate_temp
    dsb     sy
    isb

    SCREEN_MARK 2

1:
    // Enable MMU, note that the function is not allowed to use any stack
    adr     x0, _ZN3ams6hvisor9MemoryMap11imageLayoutE
    ldr     x18, =_postMmuEnableReturnAddr
    // ams::hvisor::MemoryMap::EnableMmu(ams::hvisor::MemoryMap::LoadImageLayout const*)
    bl      _ZN3ams6hvisor9MemoryMap9EnableMmuEPKNS1_15LoadImageLayoutE

    // This is where we will land on exception return after enabling the MMU:
_postMmuEnableReturnAddr:
    SCREEN_MARK 3
    // Still no stack. x0 = sp, x1 = crash sp
    mov     w0, w22
    // ams::hvisor::MemoryMap::GetBootStacks(unsigned int)
    bl      _ZN3ams6hvisor9MemoryMap13GetBootStacksEj
    mov     x23, x1

    // Select sp_el2
    msr     spsel, #1

    mov     sp, x0
    msr     sp_el0, x23

    // Set up x18, other sysregs, BSS, etc.
    // Don't call init array to save space?
    mov     w0, w22
    mov     w1, w19
    mov     x2, x21
    // ams::hvisor::InitializeSystem(unsigned int, bool, unsigned long)
    bl      _ZN3ams6hvisor16InitializeSystemEjbm

    SCREEN_MARK 4

    // Save x18 and the crash stack pointer, reserve space for the guest exception frame
    stp     x18, x23, [sp, #-0x10]!
    sub     sp, sp, #EXCEP_STACK_FRAME_SIZE

    prfm    pstl1keep, [x18]

    mov     x0, sp
    mov     x1, x20
    // ams::hvisor::Main(ams::hvisor::ExceptionStackFrame*, unsigned long)
    bl      _ZN3ams6hvisor4MainEPNS0_19ExceptionStackFrameEm

    SCREEN_MARK 5

    dsb     sy
    isb

    // Jump to kernel
    mov     x0, sp
    // ams::hvisor::ExceptionReturnPreprocess(ams::hvisor::ExceptionStackFrame*)
    bl      _ZN3ams6hvisor25ExceptionReturnPreprocessEPNS0_19ExceptionStackFrameE
    b       _restoreAllRegisters

.pool

// ams::hvisor::MemoryMap::imageLayout
.global     _ZN3ams6hvisor9MemoryMap11imageLayoutE
_ZN3ams6hvisor9MemoryMap11imageLayoutE:
    .quad       __start_pa__
    .quad       __image_size__
    .quad       __temp_pa__
    .quad       __max_temp_size__
    .quad       __temp_size__
    .quad       __vectors_start__
