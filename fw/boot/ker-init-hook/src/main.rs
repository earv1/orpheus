//! Cappsu `KER_INIT.BIN` cold-boot hook (`0x108864..0x108A00`, <= 412 bytes).
//!
//! Replaces `KER_INIT.BIN`'s first instruction (`0x108000: bl 0x108172`) with
//! `bl 0x108864`. Reads physical Block 2049 Page 0 (`row 0x080100`, 8 KiB =
//! 8 x 1 KiB 24-bit BCH ECC sectors) into `0x0012_8000` (`stage2-nand`),
//! checks the `"YSTN"` header magic, and calls `0x0012_8011`.
//!
//! On any NAND error, bad magic, or clean `0` return from `stage2-nand`
//! (LRADC6 stock-hold key, 3-strike tripped, or invalid Block 2048), restores
//! GPIO MFP pins and registers and tail-branches to `0x108172` (stock boot).

#![no_std]
#![no_main]

core::arch::global_asm!(
    ".syntax unified",
    ".thumb",
    ".section .hook_entry, \"ax\"",
    ".global _ker_init_hook",
    ".type _ker_init_hook, %function",
    ".thumb_func",
    "_ker_init_hook:",
    "    push {{r0-r12, lr}}",

    // Save 14 shared GPIO MFP registers (0xC01C_0004..0x0034 + 0x0044) on stack
    // (14 words = 56 bytes) and switch them to parallel NAND function 1.
    "    sub sp, #56",
    "    ldr r4, =0xC01C0004",
    "    mov r5, sp",
    "    movs r6, #0",
    "1:",
    "    ldr r0, [r4, r6]",
    "    str r0, [r5, r6]",
    "    adds r6, #4",
    "    cmp r6, #52",
    "    bne 1b",
    "    ldr r0, [r4, #0x40]",
    "    str r0, [r5, #52]",

    // Configure NAND MFP drive levels: D0..D7=0x2001, ALE/CLE/CE1=0x1001,
    // RE/WE=0x3001, RB=0x1101.
    "    movw r0, #0x2001",
    "    movs r6, #0",
    "2:",
    "    str r0, [r4, r6]",
    "    adds r6, #4",
    "    cmp r6, #32",
    "    bne 2b",
    "    sub.w r1, r0, #0x1000", // 0x1001
    "    add.w r2, r0, #0x1000", // 0x3001
    "    add.w r3, r1, #0x100",  // 0x1101
    "    str r1, [r4, #0x20]",
    "    str r1, [r4, #0x24]",
    "    str r2, [r4, #0x28]",
    "    str r2, [r4, #0x2C]",
    "    str r1, [r4, #0x30]",
    "    str r3, [r4, #0x40]",

    // r7 = NAND_BASE (0xC015_0000), r8 = DMA0_BASE (0xC007_0100)
    "    ldr r7, =0xC0150000",
    "    ldr r8, =0xC0070100",

    // Configure NAND controller for CAPPSU_MICRON_8GB (cmd_fe=0, row_bytes=3, 24-bit BCH, udata=4)
    "    ldr r0, [r7, #0x00]",
    "    movw r1, #0x3078",
    "    bics r0, r1",
    "    orr r0, #0x09",
    "    str r0, [r7, #0x00]",
    "    movs r0, #0",
    "    str r0, [r7, #0x5C]",
    "    str r0, [r7, #0x14]",
    "    ldr r0, =0x00080100", // Block 2049, Page 0
    "    str r0, [r7, #0x18]",
    "    ldr r0, [r7, #0x08]",
    "    movw r1, #0x373",
    "    bics r0, r1",
    "    movw r1, #0x121",
    "    orrs r0, r1",
    "    str r0, [r7, #0x08]",
    "    ldr r0, [r7, #0x38]",
    "    movw r1, #0xF03",
    "    bics r0, r1",
    "    orr r0, #0x84",
    "    str r0, [r7, #0x38]",
    "    orr r11, r0, #1",     // r11 = NAND_REG(0x38) value with start=1, dir=read
    "    mov.w r3, #0x400",
    "    str r3, [r7, #0x0C]",

    // Issue Page Read (0x00..0x30)
    "    movw r0, #0x3000",
    "    str r0, [r7, #0x20]",
    "    movw r0, #0x626C",
    "    str r0, [r7, #0x24]",
    "    str r11, [r7, #0x38]",

    // Wait NAND busy (bit 31 == 0) then ready (bit 1 == 1)
    "    mov.w r2, #0x40000",
    "3:",
    "    ldr r0, [r7, #0x04]",
    "    cmp r0, #0",
    "    bpl 4f",
    "    subs r2, #1",
    "    bne 3b",
    "    b 9f",
    "4:",
    "    mov.w r2, #0x40000",
    "5:",
    "    ldr r0, [r7, #0x04]",
    "    lsls r0, r0, #30",
    "    bmi 6f",
    "    subs r2, #1",
    "    bne 5b",
    "    b 9f",

    // Read 8 x 1 KiB sectors into 0x0012_8000 (DMA addr 0x0002_8000)
    "6:",
    "    movs r6, #0",           // data_col = 0, 0x400, ..., 0x1C00
    "    mov.w r9, #0x00028000", // dst_dma
    "    movw r10, #0x2000",     // spare_col = 8192 + sec * 46
    "7:",
    "    orr r0, r6, r10, lsl #16",
    "    str r0, [r7, #0x14]",
    "    ldr r0, =0xE005E005",
    "    str r0, [r7, #0x20]",
    "    ldr r0, =0x71746164",
    "    str r0, [r7, #0x24]",
    "    str r11, [r7, #0x38]",

    // DMA0: NAND FIFO (0xC015_0010) -> SRAM (r9), 1024 bytes (r3 = 0x400)
    "    movs r0, #0x98",
    "    str r0, [r8, #0x00]",
    "    adds r0, r7, #0x10",
    "    str r0, [r8, #0x08]",
    "    str r9, [r8, #0x10]",
    "    str r3, [r8, #0x18]",
    "    movs r0, #1",
    "    str r0, [r8, #0x04]",

    // Wait NAND busy (bit 31) == 0 and DMA0 start (bit 0) == 0
    "    mov.w r2, #0x40000",
    "8:",
    "    ldr r0, [r7, #0x04]",
    "    ldr r1, [r8, #0x04]",
    "    orr r1, r0, r1, lsl #31",
    "    cmp r1, #0",
    "    bpl 81f",
    "    subs r2, #1",
    "    bne 8b",
    "    b 9f",

    // Check ECC uncorrectable ((stat & 0x3F_0000) == 0x3F_0000)
    "81:",
    "    ubfx r0, r0, #16, #6",
    "    cmp r0, #0x3F",
    "    beq 9f",
    "",
    "    // nand_clean",
    "    ldr r0, [r7, #0x00]",
    "    bic r0, #1",
    "    str r0, [r7, #0x00]",
    "    adds r0, #1",
    "    str r0, [r7, #0x00]",
    "    mov.w r2, #0x8000",
    "82:",
    "    ldr r0, [r7, #0x04]",
    "    cmp r0, #0",
    "    bpl 83f",
    "    subs r2, #1",
    "    bne 82b",
    "83:",

    "    add r9, r9, r3",
    "    adds r6, r6, r3",
    "    add.w r10, r10, #46",
    "    cmp r6, #0x2000",
    "    bne 7b",
    "    b 91f",

    // Error path: stop DMA0, nand_clean, r6 = 0
    "9:",
    "    movs r6, #0",
    "    str r6, [r8, #0x04]",
    "    ldr r0, [r7, #0x00]",
    "    bic r0, #1",
    "    str r0, [r7, #0x00]",
    "    adds r0, #1",
    "    str r0, [r7, #0x00]",

    // Restore 14 GPIO MFP registers from stack
    "91:",
    "    movs r2, #0",
    "92:",
    "    ldr r0, [r5, r2]",
    "    str r0, [r4, r2]",
    "    adds r2, #4",
    "    cmp r2, #52",
    "    bne 92b",
    "    ldr r0, [r5, #52]",
    "    str r0, [r4, #0x40]",
    "    add sp, #56",

    "    cbz r6, 99f",
    "    mov.w r0, #0x00128000",
    "    ldr r1, [r0]",
    "    ldr r2, =0x4E545359", // "YSTN"
    "    cmp r1, r2",
    "    bne 99f",
    "    adds r0, #0x11",      // 0x0012_8011 (_stage2_nand_start, Thumb)
    "    blx r0",

    // Stock fallback: restore registers & lr, tail-branch to original KER_INIT callee (0x108172)
    "99:",
    "    pop {{r0-r12, lr}}",
    "    b.w __ker_init_orig_target",
    ".ltorg",
);

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {
        core::hint::spin_loop();
    }
}
