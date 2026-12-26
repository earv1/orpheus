//! ymon RAM payload: safe parallel NAND erase/program/read/CRC for Cappsu.
//!
//! Arguments at `0x11F800`: `[op, arg1, arg2, arg3]`
//! Data buffer at `0x122000` (up to 64 KiB = 8 pages of 8 KiB).
//!
//! Operations:
//! - `0`: `nand::init()`
//! - `1`: `erase_block(arg1 = block)` (enforces `502..=3899` in HAL)
//! - `2`: `program_pages(arg1 = start_row, arg2 = num_pages [1..=8])` from `0x122000`
//! - `3`: `read_page(arg1 = row)` into `0x122000` (8 KiB via `read_sector_dma`), returns CRC32 in `out[2]`
//! - `4`: `crc_pages(arg1 = start_row, arg2 = total_bytes)` reads pages via `read_sector_dma` into `0x122000`
//!        and returns cumulative IEEE CRC32 in `out[2]` and ECC error count in `out[3]`
//!
//! Result: four words `[status, detail, crc32, ecc_errors]`
//! Status codes:
//! - `0`: OK
//! - `0xBAD`: Refused (block out of `502..=3899`)
//! - `0xFA11`: ProgramFailed (NAND status bit 0 set)
//! - `0xECC`: EccUncorrectable
//! - `0x7173`: Timeout / DmaTimeout
//! - `0x10`: Invalid argument

#![no_std]
#![no_main]

use atj2157_hal::nand::{self, Config};

const ARGS: *const u32 = 0x0011_F800 as *const u32;
const DATA_ADDR: u32 = 0x0012_4000;
const PAGE_SIZE: u32 = 8192;
const MAX_BATCH_PAGES: u32 = 8;

#[repr(C)]
pub struct Res {
    addr: *const u32,
    size: u32,
}

static mut OUT: [u32; 4] = [0; 4];
static mut RES: Res = Res { addr: core::ptr::null(), size: 0 };

unsafe extern "C" {
    static mut __bss_start: u32;
    static mut __bss_end: u32;
}

fn crc32_update(mut crc: u32, data: &[u8]) -> u32 {
    for &b in data {
        crc ^= u32::from(b);
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    crc
}

fn err_code(e: nand::Error) -> u32 {
    match e {
        nand::Error::Refused => 0xBAD,
        nand::Error::ProgramFailed => 0xFA11,
        nand::Error::EccUncorrectable => 0xECC,
        nand::Error::Timeout | nand::Error::DmaTimeout => 0x7173,
        nand::Error::InvalidSector | nand::Error::UnsupportedMode => 0x10,
    }
}

fn read_full_page(cfg: &Config, row: u32, dst: u32) -> Result<(), nand::Error> {
    let sectors = cfg.sectors_per_page();
    let sec_bytes = cfg.sector_bytes();
    for s in 0..sectors {
        // SAFETY: `dst` points to the 8 KiB SRAM0 buffer at `0x122000`, DMA0 is idle.
        unsafe {
            nand::read_sector_dma(cfg, row, s, dst + s * sec_bytes)?;
        }
    }
    Ok(())
}

#[unsafe(no_mangle)]
#[unsafe(link_section = ".entry")]
pub extern "C" fn payload_entry() -> *const Res {
    // SAFETY: ymon does not zero .bss; the region is this payload's own.
    unsafe {
        let mut p = &raw mut __bss_start;
        while p < &raw mut __bss_end {
            p.write_volatile(0);
            p = p.add(1);
        }
    }

    // SAFETY: argument block filled by ymon.
    let (op, arg1, arg2, _arg3) = unsafe {
        (
            ARGS.read_volatile(),
            ARGS.add(1).read_volatile(),
            ARGS.add(2).read_volatile(),
            ARGS.add(3).read_volatile(),
        )
    };

    let cfg = Config::CAPPSU_MICRON_8GB;
    let mut status: u32 = 0;
    let mut detail: u32 = 0;
    let mut crc: u32 = 0;
    let mut ecc_errs: u32 = 0;

    match op {
        0 => {
            nand::init();
        }
        1 => {
            if let Err(e) = nand::erase_block(&cfg, arg1) {
                status = err_code(e);
                detail = arg1;
            }
        }
        2 => {
            let count = arg2;
            if count == 0 || count > MAX_BATCH_PAGES {
                status = 0x10;
                detail = count;
            } else {
                for i in 0..count {
                    let row = arg1 + i;
                    let src = DATA_ADDR + i * PAGE_SIZE;
                    // SAFETY: host populated `count * 8192` bytes at `0x122000`; DMA0 is idle.
                    if let Err(e) = unsafe { nand::program_page_dma(&cfg, row, src) } {
                        status = err_code(e);
                        detail = row;
                        break;
                    }
                }
            }
        }
        3 => {
            if let Err(e) = read_full_page(&cfg, arg1, DATA_ADDR) {
                status = err_code(e);
                detail = arg1;
                if e == nand::Error::EccUncorrectable {
                    ecc_errs = 1;
                }
            } else {
                // SAFETY: `read_full_page` just filled 8192 bytes at `DATA_ADDR`.
                let buf = unsafe {
                    core::slice::from_raw_parts(DATA_ADDR as *const u8, PAGE_SIZE as usize)
                };
                crc = !crc32_update(0xFFFF_FFFF, buf);
            }
        }
        4 => {
            let mut rem = arg2;
            let mut row = arg1;
            let mut state = 0xFFFF_FFFFu32;
            while rem > 0 {
                if let Err(e) = read_full_page(&cfg, row, DATA_ADDR) {
                    status = err_code(e);
                    detail = row;
                    if e == nand::Error::EccUncorrectable {
                        ecc_errs += 1;
                    }
                    break;
                }
                let take = rem.min(PAGE_SIZE) as usize;
                // SAFETY: `read_full_page` just filled 8192 bytes at `DATA_ADDR`.
                let buf = unsafe { core::slice::from_raw_parts(DATA_ADDR as *const u8, take) };
                state = crc32_update(state, buf);
                rem -= take as u32;
                row += 1;
            }
            crc = !state;
        }
        _ => {
            status = 0x10;
            detail = op;
        }
    }

    // SAFETY: single-threaded payload; host reads result after we return.
    unsafe {
        OUT = [status, detail, crc, ecc_errs];
        RES = Res { addr: (&raw const OUT).cast(), size: 16 };
        &raw const RES
    }
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    loop {
        core::hint::spin_loop();
    }
}
