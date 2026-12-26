/*
 * Cappsu NAND Stage-2 Chainloader.
 *
 * Linked to run in high SRAM0 (`0x0012_8000..0x0012_A000`, 8 KiB = 1 NAND page)
 * safely above:
 *   - `0x0010_0000..0x0011_8000` (resident.bin load target & ymon)
 *   - `0x0010_8000..0x0010_8A00` (KER_INIT.BIN)
 *   - `0x0010_E900..0x0011_9F80` (brec0)
 *   - `0x0011_9F80..0x0011_DF80` (KER_TEXT.BIN)
 * and below `PERSIST_BASE` (`0x0013_7C00`).
 *
 * Fits in a single 8 KiB NAND page (Block 2049, Page 0, row `0x080100`).
 * Header `"YSTN"` at `0x0012_8000`, Thumb entry `_stage2_nand_start` at `0x0012_8011`.
 * Scratch / `.bss` lives at `0x0012_A000..0x0012_C000`.
 * When committing to boot Orpheus, the stack moves to `0x0013_7800` before
 * overwriting `0x0010_0000`.
 */
ENTRY(_stage2_nand_start)

MEMORY
{
    STAGE2  (rwx) : ORIGIN = 0x00128000, LENGTH = 0x2000
    SCRATCH (rw)  : ORIGIN = 0x0012A000, LENGTH = 0x2000
}

SECTIONS
{
    .hdr :
    {
        KEEP(*(.ystn_header))
    } > STAGE2

    .text 0x00128010 :
    {
        KEEP(*(.ystn_entry))
        *(.text .text.*)
    } > STAGE2

    .rodata : ALIGN(4)
    {
        *(.rodata .rodata.*)
    } > STAGE2

    .data : ALIGN(4)
    {
        *(.data .data.*)
        . = ALIGN(4);
    } > STAGE2

    __stage2_nand_end = .;

    .bss (NOLOAD) : ALIGN(4)
    {
        __bss_start = .;
        *(.bss .bss.* COMMON)
        . = ALIGN(4);
        __bss_end = .;
    } > SCRATCH

    .uninit (NOLOAD) : ALIGN(4)
    {
        *(.uninit .uninit.*)
    } > SCRATCH

    ASSERT(__stage2_nand_end <= 0x0012A000, "stage2-nand must fit in one 8 KiB NAND page")

    /DISCARD/ :
    {
        *(.vectors .vectors.*)
        *(.init .init.*)
        *(.ARM.exidx .ARM.exidx.*)
        *(.ARM.extab .ARM.extab.*)
        *(.comment)
    }
}

/* Symbols referenced by atj2157-hal start-up/fault code; unused here. */
__stack_bottom = 0x0012A000;
__stack_top = 0x00137800;
__stack_guard = 0x0012A000;
__sbss = 0;
__ebss = 0;
__sdata = 0;
__edata = 0;
__sidata = 0;
