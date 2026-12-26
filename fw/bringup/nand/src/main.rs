//! `nand` — Parallel NAND bring-up image (read-only: zero flash writes).
//!
//! Tests 1 KiB hardware-ECC sector reads into SRAM2 (the pager's target RAM),
//! measures cold (new page) and warm (same page) latency in µs, verifies CRC32
//! against `brec0` (8 KiB), benchmarks `CMU_NANDCLK` settings, and checks
//! pin-mux coexistence with LCD DMA and `LRADC6`.
//!
//! Counters:
//!  0 brec0 8 KiB CRC32 match (1/0)    5 LCD DMA ok after NAND reads (1/0)
//!  1 brec0 8 KiB CRC32                6 LRADC6 (before << 16 | after)
//!  2 cold 1 KiB read µs (clk 0x10)    7 cold 1 KiB read µs (clk 0x22)
//!  3 warm 1 KiB read µs (clk 0x10)    8 cold 1 KiB read µs (clk 0x21)
//!  4 full 8 KiB page µs (clk 0x10)    9 cold 1 KiB read µs (clk 0x20)

#![no_std]
#![no_main]

use atj2157_hal::nand::{self, Config};
use atj2157_hal::{self as hal, dma, executor, log, pac, persist, time, wdt};
use embassy_executor::Spawner;
use embassy_time::Timer;
use orpheus_proto::hash::crc32;
use orpheus_proto::result::Verdict;
use static_cell::StaticCell;
use yoton_bsp::display::Display;
use yoton_bsp::{display, keys};

/// DMA target in SRAM2 (same region the pager loads code lines into).
const SLOT: u32 = 0x0020_0000;
/// Expected CRC32 of Cappsu `brec0.bin[0..8192]` (block 3, row 768).
const EXPECTED_BREC0_CRC32: u32 = 0x8CDD_07EF;

fn slot_slice(len: usize) -> &'static [u8] {
    // SAFETY: SRAM2 is enabled by crt0 and unused by this RAM bring-up image.
    unsafe { core::slice::from_raw_parts(SLOT as *const u8, len) }
}

fn bench_clk(cfg: &Config, row: u32, clk: u32) -> u32 {
    nand::set_clock(clk);
    nand::invalidate_cache();
    // SAFETY: SRAM2 is unused; DMA channel 0 is idle; LCD DMA is finished.
    unsafe { core::ptr::write_bytes(SLOT as *mut u8, 0xA5, 8192) };
    let t0 = time::now_us();
    let ok0 = unsafe { nand::read_sector_dma(cfg, row, 0, SLOT) }.is_ok();
    let dt = (time::now_us() - t0) as u32;
    if !ok0 {
        return 0xFFFF_FFFF;
    }
    for s in 1..8u32 {
        if unsafe { nand::read_sector_dma(cfg, row, s, SLOT + s * 1024) }.is_err() {
            return 0xFFFF_FFFE;
        }
    }
    if crc32(slot_slice(8192)) == EXPECTED_BREC0_CRC32 {
        dt
    } else {
        0xFFFF_FFFD
    }
}

#[embassy_executor::task]
async fn run(test_id: u32) {
    let mut r = persist::Results::begin(test_id);
    let cfg = Config::CAPPSU_MICRON_8GB;
    let brec_row = 3u32 * u32::from(cfg.pages_per_block);

    // Initialise keys (LRADC6) and LCD first to test pin-mux coexistence.
    keys::init();
    Timer::after_millis(10).await;
    let l2_before = keys::sample().ladder2;

    let fb = display::take_framebuffer().unwrap_or_else(|| wdt::reboot(wdt::Target::Adfu));
    // SAFETY: channel 1 is the display's; nothing else in this image uses it.
    let mut disp = Display::new(unsafe { dma::Channel::steal(1) });
    fb.as_mut_slice().fill(0x001F); // solid blue
    let lcd_ok_before = disp.flush_blocking(fb.as_slice());

    // Initialise parallel NAND controller (default clk 0x10).
    nand::init();

    // 1. Cold 1 KiB read + warm 1 KiB read on brec0 (row 768) at clk 0x10.
    // SAFETY: SRAM2 is unused; DMA channel 0 is idle; LCD DMA is finished.
    unsafe { core::ptr::write_bytes(SLOT as *mut u8, 0xA5, 8192) };
    let t0 = time::now_us();
    let ok0 = unsafe { nand::read_sector_dma(&cfg, brec_row, 0, SLOT) }.is_ok();
    let cold_us = (time::now_us() - t0) as u32;

    let t0 = time::now_us();
    let ok1 = unsafe { nand::read_sector_dma(&cfg, brec_row, 1, SLOT + 1024) }.is_ok();
    let warm_us = (time::now_us() - t0) as u32;

    // 2. Full 8 KiB page read of brec0 (row 768) at clk 0x10.
    nand::invalidate_cache();
    let t0 = time::now_us();
    let mut ok_page = true;
    for s in 0..8u32 {
        if unsafe { nand::read_sector_dma(&cfg, brec_row, s, SLOT + s * 1024) }.is_err() {
            ok_page = false;
            break;
        }
    }
    let page_us = (time::now_us() - t0) as u32;
    let brec_crc = crc32(slot_slice(8192));
    let crc_ok = ok0 && ok1 && ok_page && brec_crc == EXPECTED_BREC0_CRC32;

    r.set(0, u32::from(crc_ok));
    r.set(1, brec_crc);
    r.set(2, cold_us);
    r.set(3, warm_us);
    r.set(4, page_us);

    // 3. Benchmark faster CMU_NANDCLK words (CorePLL / dividers), restoring 0x10 after.
    let us_22 = bench_clk(&cfg, brec_row, 0x22);
    let us_21 = bench_clk(&cfg, brec_row, 0x21);
    let us_20 = bench_clk(&cfg, brec_row, 0x20);
    nand::set_clock(0x10);
    r.set(7, us_22);
    r.set(8, us_21);
    r.set(9, us_20);

    // 4. Verify LCD DMA and LRADC6 still work cleanly after NAND reads.
    fb.as_mut_slice().fill(0x07E0); // solid green
    let lcd_ok_after = disp.flush_blocking(fb.as_slice());
    r.set(5, u32::from(lcd_ok_before && lcd_ok_after));

    Timer::after_millis(10).await;
    let l2_after = keys::sample().ladder2;
    r.set(6, (u32::from(l2_before) << 16) | u32::from(l2_after));

    let pass = crc_ok && lcd_ok_before && lcd_ok_after;
    let mut msg = log::LineBuf::new();
    msg.push_str("crc=")
        .push_u32(u32::from(crc_ok))
        .push_str(" cold=")
        .push_u32(cold_us)
        .push_str("us warm=")
        .push_u32(warm_us)
        .push_str("us page=")
        .push_u32(page_us)
        .push_str("us fast=")
        .push_u32(us_21)
        .push_str("us");
    msg.emit();
    r.flush(if pass { Verdict::Pass } else { Verdict::Fail }, msg.as_bytes());
    Timer::after_millis(100).await;
    wdt::reboot(wdt::Target::Adfu);
}

static MAIN: StaticCell<executor::MainExecutor> = StaticCell::new();

#[unsafe(no_mangle)]
extern "C" fn main() -> ! {
    log::init();
    hal::init();
    wdt::start(pac::rtc::wd::PERIOD_5S6);
    wdt::feed_from_idle(true);
    let test_id = persist::test_request().map_or(0, |(id, _)| id);
    MAIN.init(executor::MainExecutor::new()).run(|s: Spawner| {
        s.spawn(run(test_id).unwrap());
    })
}

#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    hal::panic(info)
}
