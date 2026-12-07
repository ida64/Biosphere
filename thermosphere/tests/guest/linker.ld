OUTPUT_ARCH(aarch64)
ENTRY(_start)

SECTIONS
{
    /* Where we're loaded: see LOAD_ADDRESS in the Makefile. */
    . = LOAD_ADDRESS;

    .text : {
        KEEP(*(.text.start))
        *(.text .text.*)
    }

    .rodata : { *(.rodata .rodata.*) }
    .data : { *(.data .data.*) }

    . = ALIGN(16);
    __bss_start__ = .;
    .bss (NOLOAD) : {
        *(.bss .bss.* COMMON)
        . = ALIGN(16);
    }
    __bss_end__ = .;

    /* One 16KB stack per core, see STACK_SIZE_SHIFT in start.s. */
    . = ALIGN(0x4000);
    . += 4 * 0x4000;
    __stacks_end__ = .;

    /DISCARD/ : { *(.comment .note* .eh_frame*) }
}
