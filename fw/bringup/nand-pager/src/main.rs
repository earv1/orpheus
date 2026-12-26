//! `nand-pager` — Real Cortex-M4 MPU MemManage demand-paging test backed by
//! Cappsu's parallel Micron 8 GB MLC NAND (`atj2157-hal/nand-pager`).
//!
//! Read-only: maps 4 rodata pages (32 KiB) starting at `brec0` (NAND row 0x200)
//! into the MPU rodata window (`RO_WIN = 0x0030_0000`), faults all 8 lines of
//! `brec0` in via MemManage, checks CRC32, tests cache hit (0 extra loads),
//! forces eviction across 4 pages (exceeding the 2-slot rodata cache), reloads
//! `brec0` and re-checks CRC32, and verifies LCD DMA still works cleanly.

#![no_std]
#![no_main]

use core::sync::atomic::Ordering;

use atj2157_hal::{self as hal, dma, executor, log, nand, pac, pager, persist, wdt};
use embassy_executor::Spawner;
use embassy_time::Timer;
use orpheus_pager::ro_page_va;
use orpheus_proto::result::Verdict;
use static_cell::StaticCell;
use yoton_bsp::display::{self, Display};

/// Known CRC32 of Cappsu's `brec0` (8 KiB at block 3, row 768).
const EXPECTED_BREC0_CRC32: u32 = 0x8cdd_07ef;
const BREC0_ROW: u32 = 3 * 256;

fn crc32_va(va: u32, len: usize) -> u32 {
    let mut crc = 0xFFFF_FFFFu32;
    let ptr = va as *const u8;
    for i in 0..len {
        // SAFETY: `va..va+len` lies inside the MPU-mapped rodata paging window.
        let b = unsafe { core::ptr::read_volatile(ptr.add(i)) };
        crc ^= u32::from(b);
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}



#[embassy_executor::task]
async fn run(test_id: u32) {
    let mut r = persist::Results::begin(test_id);

    // 1. Bring up LCD first so shared GPIO0-11 are active on the 8080 bus.
    let fb = display::take_framebuffer().unwrap_or_else(|| wdt::reboot(wdt::Target::Adfu));
    fb.as_mut_slice().fill(0x001F); // blue
    // SAFETY: DMA channel 1 is the display's; unused elsewhere in this image.
    let mut disp = Display::new(unsafe { dma::Channel::steal(1) });
    let lcd_before = disp.flush_blocking(fb.as_slice());

    // 2. Init parallel NAND and arm the real MPU demand pager over 4 rodata pages
    //    (32 KiB) starting at brec0 (row 0x200).
    nand::init();
    pager::init(BREC0_ROW * 8192, 0, 4, 0);

    // 3. Cold read of page 0 (brec0, 8 KiB) through RO_WIN via MemManage faults.
    let crc1 = crc32_va(ro_page_va(0), 8192);
    let s1 = pager::stats();

    // 4. Warm re-read of page 0: must be a 100% MPU hit (0 new loads).
    let crc2 = crc32_va(ro_page_va(0), 8192);
    let s2 = pager::stats();

    // 5. Touch pages 1, 2, 3 (each 8 KiB) to force eviction of page 0 from the
    //    2-slot SRAM3 rodata cache, then reload page 0 and verify CRC32 again.
    let _c1 = crc32_va(ro_page_va(1), 8192);
    let _c2 = crc32_va(ro_page_va(2), 8192);
    let _c3 = crc32_va(ro_page_va(3), 8192);
    let crc3 = crc32_va(ro_page_va(0), 8192);
    let s3 = pager::stats();

    // 6. Verify LCD DMA still works cleanly after 40 NAND page-fault loads.
    fb.as_mut_slice().fill(0x07E0); // green
    let lcd_after = disp.flush_blocking(fb.as_slice());

    let errs = pager::LOAD_ERRORS.load(Ordering::Relaxed);
    let load_us = pager::LOAD_US.load(Ordering::Relaxed);
    let load_max_us = pager::LOAD_MAX_US.load(Ordering::Relaxed);

    let crc_ok = crc1 == EXPECTED_BREC0_CRC32
        && crc2 == EXPECTED_BREC0_CRC32
        && crc3 == EXPECTED_BREC0_CRC32;
    let hit_ok = s1.loads == 8 && s2.loads == 8 && s3.loads == 40;
    let pass = crc_ok && hit_ok && errs == 0 && lcd_before && lcd_after;

    r.set(0, u32::from(crc_ok));
    r.set(1, crc1);
    r.set(2, s1.loads);
    r.set(3, s2.loads);
    r.set(4, s3.loads);
    r.set(5, s3.ro_faults);
    r.set(6, load_us);
    r.set(7, load_max_us);
    r.set(8, errs);
    r.set(9, u32::from(lcd_before && lcd_after));

    let mut msg = log::LineBuf::new();
    msg.push_str("crc=")
        .push_u32(u32::from(crc_ok))
        .push_str(" loads=")
        .push_u32(s1.loads)
        .push_str("/")
        .push_u32(s2.loads)
        .push_str("/")
        .push_u32(s3.loads)
        .push_str(" avg=")
        .push_u32(if s3.loads > 0 { load_us / s3.loads } else { 0 })
        .push_str("us max=")
        .push_u32(load_max_us)
        .push_str("us err=")
        .push_u32(errs);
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
