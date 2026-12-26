//! Cappsu parallel-NAND boot stage 2.
//!
//! Runs in high SRAM0 (`0x0012_8000..0x0012_A000`, 8 KiB = 1 NAND page),
//! safely above `0x0010_0000..0x0012_0000` (`resident.bin`, `KER_INIT.BIN`,
//! `brec0`, `KER_TEXT.BIN`, `ymon`) and below `PERSIST_BASE` (`0x0013_7C00`).
//!
//! Decision order:
//! 1. Mailbox `"ADFU"` at `0x137FF4` -> boot ROM USB recovery (`0x11D5`/`0x1259`/`0x1145`).
//! 2. Any front button held on `LRADC6` (`PMU+0x64` < `700`) -> clear boot counter
//!    and return cleanly to stock `KER_INIT.BIN`.
//! 3. 3-strike boot counter at `0x137FF8` (`orpheus_proto::boot`) -> if 3 consecutive
//!    failed starts, clear counter and return cleanly to stock `KER_INIT.BIN`.
//! 4. Read and validate `SlotHeader` (`"YFW1"` + header CRC32 + bounds) and
//!    `resident.bin` byte sum from Block 2048 (`row 0x080000`) into scratch RAM
//!    (`0x0012_A000`) WITHOUT touching `0x0010_0000`. On any error, return cleanly
//!    to stock `KER_INIT.BIN`.
//! 5. Increment boot counter, write `BootInfo` to `0x137FFC`, switch `sp` to
//!    `0x0013_7800` with interrupts masked, load `resident.bin` to `0x0010_0000`,
//!    and jump to `entry` (`0x0010_0001`).

#![no_std]
#![no_main]

use core::ptr::{read_volatile as rd, write_volatile as wr};

use atj2157_hal::nand::{self, Config};
use orpheus_proto::boot::{count_word, parse_count};
use orpheus_proto::mailbox::{
    ADDR_ADFU, ADDR_BOOT_COUNT, ADFU_MAGIC, BASE, BOOT_COUNT_LIMIT, BootInfo, OFF_BOOT_INFO,
    PATH_FIRMWARE, PATH_VENDOR,
};
use orpheus_proto::slot::SlotHeader;

const MB_ADFU: *mut u32 = ADDR_ADFU as *mut u32;
const MB_COUNT: *mut u32 = ADDR_BOOT_COUNT as *mut u32;
const MB_INFO: *mut u32 = (BASE + OFF_BOOT_INFO as u32) as *mut u32;

/// Cappsu Orpheus firmware slot: physical Block 2048 (`row 0x080000`, 2 MiB).
const SLOT_ROW: u32 = 2048 * 256;
const SLOT_BYTES: u32 = 256 * 8192;
const SECTOR_BYTES: u32 = 1024;

/// Maximum resident image size that fits below `stage2-nand` (`0x0012_8000`).
const IMAGE_MAX: u32 = 0x0002_7000;

/// Threshold on `LRADC6` (`PMU+0x64`, 10-bit): idle is ~1023; any front button
/// pulls the ladder well below 700.
const STOCK_HOLD_THRESHOLD: u32 = 700;

const WDT: *mut u32 = 0xC003_001C as *mut u32;
const GPIO17_MFP: *mut u32 = 0xC01C_0048 as *mut u32;
const LADDER2_PAD: *mut u32 = 0xC01C_0304 as *mut u32;
const CMU_CLKEN0: *mut u32 = 0xC000_1008 as *mut u32;
const PMUADC_CTL: *mut u32 = 0xC001_0038 as *mut u32;
const LRADC6_DATA: *const u32 = 0xC001_0064 as *const u32;

/// 1 KiB sector scratch buffer in `.bss` (`0x0012_A000`), 4-byte aligned for DMA0.
static mut SEC_BUF: [u32; 256] = [0; 256];

unsafe extern "C" {
    static mut __bss_start: u32;
    static mut __bss_end: u32;
}

core::arch::global_asm!(
    ".section .ystn_header, \"a\"",
    ".word 0x4E545359, 1, 0, 0", // "YSTN", version 1
);

#[inline(always)]
fn feed() {
    // SAFETY: watchdog register.
    unsafe { wr(WDT, rd(WDT) | 1) };
}

/// Boot ROM USB recovery (ROM entry points [HW], matching `fw/boot/stage2`).
#[inline(never)]
fn adfu(info: u32) -> ! {
    // SAFETY: persistent mailbox word.
    unsafe { wr(MB_INFO, info) };
    // SAFETY: restore cold-boot interrupt state (ROM vectors, NVIC disabled/cleared)
    // before entering ROM ADFU.
    unsafe {
        core::arch::asm!(
            "cpsid i",
            "ldr r0, =0xe000e180",
            "mvn r1, #0",
            "str r1, [r0]",
            "str r1, [r0, #4]",
            "str r1, [r0, #0x100]",
            "str r1, [r0, #0x104]",
            "ldr r0, =0xe000ed08",
            "movs r1, #0",
            "str r1, [r0]",
            "dsb",
            "isb",
            "cpsie i",
            out("r0") _, out("r1") _,
        );
    }
    // SAFETY: ROM Thumb entry points at fixed addresses.
    unsafe {
        let c1: extern "C" fn() = core::mem::transmute(0x11D5usize);
        let c2: extern "C" fn() = core::mem::transmute(0x1259usize);
        let a: extern "C" fn() -> ! = core::mem::transmute(0x1145usize);
        c1();
        c2();
        a()
    }
}

/// Sample `LRADC6` (`PMU+0x64`) while saving and restoring the shared GPIO17 MFP
/// pad so stock firmware sees unchanged pin state on fallback.
#[inline(never)]
fn sample_lradc6() -> u32 {
    // SAFETY: GPIO17 MFP, CMU, and PMU LRADC6 registers.
    unsafe {
        let saved_mfp = rd(GPIO17_MFP);
        let saved_pad = rd(LADDER2_PAD);

        wr(GPIO17_MFP, 0x303B);
        wr(LADDER2_PAD, 0x3001);
        wr(CMU_CLKEN0, rd(CMU_CLKEN0) | (1 << 27));
        wr(PMUADC_CTL, rd(PMUADC_CTL) | 0x210);

        for _ in 0..80_000u32 {
            core::hint::spin_loop();
        }

        let (mut lo, mut hi) = (0x3FFu32, 0u32);
        for _ in 0..16 {
            let a = rd(LRADC6_DATA) & 0x3FF;
            if a < lo {
                lo = a;
            }
            if a > hi {
                hi = a;
            }
            for _ in 0..3000u32 {
                core::hint::spin_loop();
            }
        }

        wr(GPIO17_MFP, saved_mfp);
        wr(LADDER2_PAD, saved_pad);

        if hi - lo < 40 { hi } else { 0x3FF }
    }
}

/// Read one 1 KiB sector at byte offset `byte_off` (must be 1 KiB aligned)
/// relative to Block 2048 into `dst_cpu`.
#[inline(never)]
fn read_slot_sector(cfg: &Config, byte_off: u32, dst_cpu: u32) -> Result<(), nand::Error> {
    let linear_sec = byte_off >> 10;
    let row = SLOT_ROW + (linear_sec >> 3);
    let sec_in_page = linear_sec & 7;
    // SAFETY: caller ensures `dst_cpu` is a 4-byte-aligned 1 KiB SRAM0 buffer
    // and DMA channel 0 is idle.
    unsafe { nand::read_sector_dma(cfg, row, sec_in_page, dst_cpu) }
}

/// Verify `resident_len` bytes starting at `resident_off` in Block 2048 into
/// `SEC_BUF` (never touching `0x0010_0000`) and return their 32-bit byte sum.
#[inline(never)]
fn verify_resident_sum(cfg: &Config, resident_off: u32, resident_len: u32) -> Result<u32, nand::Error> {
    let mut sum = 0u32;
    let mut done = 0u32;
    let buf_addr = (&raw mut SEC_BUF) as u32;
    while done < resident_len {
        read_slot_sector(cfg, resident_off + done, buf_addr)?;
        let take = (resident_len - done).min(SECTOR_BYTES) as usize;
        // SAFETY: `read_slot_sector` just DMA'd `SECTOR_BYTES` into `SEC_BUF`.
        let bytes = unsafe { core::slice::from_raw_parts(buf_addr as *const u8, take) };
        for &b in bytes {
            sum = sum.wrapping_add(u32::from(b));
        }
        done += take as u32;
        if (done & 0x3FFF) == 0 {
            feed();
        }
    }
    Ok(sum)
}

/// Load `resident_len` bytes from Block 2048 into `load_addr` (`0x0010_0000`)
/// and jump to `entry` (`0x0010_0001`). Runs on the high SRAM0 stack (`0x0013_7800`)
/// with interrupts masked so overwriting `0x0010_0000` is completely safe.
#[inline(never)]
extern "C" fn do_load_and_jump(resident_off: u32, resident_len: u32, load_addr: u32, entry: u32) -> ! {
    let cfg = Config::CAPPSU_MICRON_8GB;
    let buf_addr = (&raw mut SEC_BUF) as u32;
    let mut done = 0u32;
    while done < resident_len {
        let take = (resident_len - done).min(SECTOR_BYTES);
        let dst = load_addr + done;
        if take == SECTOR_BYTES && (dst & 3) == 0 {
            if read_slot_sector(&cfg, resident_off + done, dst).is_err() {
                adfu(0x4207_0001);
            }
        } else {
            if read_slot_sector(&cfg, resident_off + done, buf_addr).is_err() {
                adfu(0x4207_0002);
            }
            // SAFETY: `SEC_BUF` holds the valid sector and `dst..dst+take` is within `resident`.
            unsafe {
                core::ptr::copy_nonoverlapping(buf_addr as *const u8, dst as *mut u8, take as usize);
            }
        }
        done += take;
        if (done & 0x3FFF) == 0 {
            feed();
        }
    }
    // SAFETY: `resident.bin` is loaded at `load_addr`; `entry` has Thumb bit set.
    unsafe {
        core::arch::asm!(
            "dsb",
            "isb",
            "bx {entry}",
            entry = in(reg) entry,
            options(noreturn)
        );
    }
}

/// Mask interrupts, move `sp` to `0x0013_7800` (above `stage2-nand`, below
/// `PERSIST_BASE`), and tail-call `do_load_and_jump`.
#[unsafe(naked)]
extern "C" fn switch_stack_and_load(
    resident_off: u32,
    resident_len: u32,
    load_addr: u32,
    entry: u32,
) -> ! {
    core::arch::naked_asm!(
        "cpsid i",
        "ldr r4, =0x00137800",
        "mov sp, r4",
        "b {target}",
        ".ltorg",
        target = sym do_load_and_jump,
    )
}

/// Entry point at `0x0012_8011` (Thumb).
///
/// Returns `0` when stock firmware should boot (LRADC6 hold key, 3-strike
/// tripped, or Block 2048 invalid). Never returns when booting Orpheus or ADFU.
#[unsafe(no_mangle)]
#[unsafe(link_section = ".ystn_entry")]
pub extern "C" fn _stage2_nand_start() -> u32 {
    // Zero `.bss` in SCRATCH (`0x0012_A000..`).
    // SAFETY: SCRATCH is owned exclusively by `stage2-nand`.
    unsafe {
        let mut p = &raw mut __bss_start;
        while p < &raw mut __bss_end {
            p.write_volatile(0);
            p = p.add(1);
        }
    }

    feed();

    // 1. Check `"ADFU"` mailbox at `0x137FF4`.
    // SAFETY: persistent mailbox words.
    unsafe {
        if rd(MB_ADFU) == ADFU_MAGIC {
            wr(MB_ADFU, 0);
            adfu(0x4204_0000 | (rd(MB_INFO) & 0xFFFF));
        }
    }

    // 2. Check LRADC6 hold key (< 700 => any front button held => boot stock).
    let k6 = sample_lradc6();
    if k6 < STOCK_HOLD_THRESHOLD {
        // SAFETY: persistent mailbox words.
        unsafe {
            wr(MB_COUNT, 0);
            wr(
                MB_INFO,
                BootInfo { path: PATH_VENDOR, attempt: 0, keys: (k6 >> 2) as u8 }.to_word(),
            );
        }
        return 0;
    }

    // 3. Check 3-strike boot counter at `0x137FF8`.
    // SAFETY: persistent boot counter word.
    let (tripped, tries) = parse_count(unsafe { rd(MB_COUNT) });
    if tripped != 0 || u32::from(tries) >= BOOT_COUNT_LIMIT {
        // SAFETY: persistent mailbox words.
        unsafe {
            wr(MB_COUNT, 0);
            wr(
                MB_INFO,
                BootInfo { path: PATH_VENDOR, attempt: (1 << 4) | tries, keys: 0 }.to_word(),
            );
        }
        return 0;
    }

    // 4. Init NAND and validate Block 2048 SlotHeader + resident sum in scratch RAM.
    nand::init();
    let cfg = Config::CAPPSU_MICRON_8GB;
    let buf_addr = (&raw mut SEC_BUF) as u32;
    if read_slot_sector(&cfg, 0, buf_addr).is_err() {
        // SAFETY: persistent mailbox word.
        unsafe {
            wr(MB_INFO, BootInfo { path: PATH_VENDOR, attempt: 0xE1, keys: 0 }.to_word());
        }
        return 0;
    }
    let mut hdr_bytes = [0u8; 128];
    // SAFETY: `SEC_BUF` holds the first 1 KiB of Block 2048.
    unsafe {
        core::ptr::copy_nonoverlapping(buf_addr as *const u8, hdr_bytes.as_mut_ptr(), 128);
    }
    let Ok(hdr) = SlotHeader::from_bytes(&hdr_bytes) else {
        // SAFETY: persistent mailbox word.
        unsafe {
            wr(MB_INFO, BootInfo { path: PATH_VENDOR, attempt: 0xE2, keys: 0 }.to_word());
        }
        return 0;
    };

    if hdr.load_addr != 0x0010_0000
        || hdr.resident_len == 0
        || hdr.resident_len > IMAGE_MAX
        || (hdr.resident_off & (SECTOR_BYTES - 1)) != 0
        || (hdr.entry & 1) != 1
        || hdr.resident_off.saturating_add(hdr.resident_len) > SLOT_BYTES
    {
        // SAFETY: persistent mailbox word.
        unsafe {
            wr(MB_INFO, BootInfo { path: PATH_VENDOR, attempt: 0xE3, keys: 0 }.to_word());
        }
        return 0;
    }

    match verify_resident_sum(&cfg, hdr.resident_off, hdr.resident_len) {
        Ok(sum) if sum == hdr.resident_sum => {}
        _ => {
            // SAFETY: persistent mailbox word.
            unsafe {
                wr(MB_INFO, BootInfo { path: PATH_VENDOR, attempt: 0xE4, keys: 0 }.to_word());
            }
            return 0;
        }
    }

    // 5. Commit: increment boot counter, record BootInfo, switch stack, load & jump!
    let next_tries = tries + 1;
    // SAFETY: persistent mailbox words.
    unsafe {
        wr(MB_COUNT, count_word(0, next_tries));
        wr(MB_INFO, BootInfo { path: PATH_FIRMWARE, attempt: next_tries, keys: 0 }.to_word());
    }
    switch_stack_and_load(hdr.resident_off, hdr.resident_len, hdr.load_addr, hdr.entry)
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    adfu(0x4207_0000)
}
