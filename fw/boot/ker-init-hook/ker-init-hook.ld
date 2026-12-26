/*
 * Cappsu KER_INIT.BIN cold-boot hook.
 *
 * Lives in the 412 zero-padded free bytes at the end of stock KER_INIT.BIN
 * (`0x108864..0x108A00`, file offset `0x864..0xA00`).
 *
 * Stock KER_INIT.BIN's first instruction at `0x108000` (`bl 0x108172`) is
 * patched to `bl 0x108864`. On stock fallback, this hook restores all
 * callee-saved registers and `lr`, then tail-branches to `0x108172`.
 */
ENTRY(_ker_init_hook)

PROVIDE(__ker_init_orig_target = 0x00108172);

MEMORY
{
    HOOK (rx) : ORIGIN = 0x00108864, LENGTH = 0x19C
}

SECTIONS
{
    .text :
    {
        KEEP(*(.hook_entry))
        *(.text .text.*)
        *(.rodata .rodata.*)
    } > HOOK

    /DISCARD/ :
    {
        *(.ARM.exidx .ARM.exidx.*)
        *(.ARM.extab .ARM.extab.*)
        *(.comment)
        *(.note.*)
        *(.data .data.* .bss .bss.*)
    }
}

ASSERT(SIZEOF(.text) <= 0x19C, "ker-init-hook must fit in 412 bytes (0x108864..0x108A00)")
