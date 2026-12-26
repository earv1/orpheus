//! `bt` — Bluetooth ATS2851 UART1 bring-up (read-only: powers BT briefly,
//! captures ready event 0x23, powers BT back off).

#![no_std]
#![no_main]

use atj2157_hal::{self as hal, executor, log, pac, persist, time, wdt};
use embassy_executor::Spawner;
use embassy_time::{Duration, Timer};
use orpheus_proto::result::Verdict;
use static_cell::StaticCell;
use yoton_bsp::bt::{self, Mode, RING};

static RING_BUF: StaticCell<[u8; RING]> = StaticCell::new();

#[embassy_executor::task]
async fn run(test_id: u32) {
    let mut r = persist::Results::begin(test_id);

    // Ensure clean off state before powering ATS2851 on.
    bt::init();
    Timer::after(Duration::from_millis(350)).await;

    // Power ATS2851 on via UART1 (GPIO38/39, 115200 8N1) + GPIO20 high,
    // wait up to 2500 ms for the AA-framed ready event (0x23).
    let ring = RING_BUF.init([0u8; RING]);
    // SAFETY: UART1 + DMA ch8/9 are unused in this bring-up image.
    let mut link = unsafe { bt::up(Mode::DEFAULT, ring) };
    let mut rx_buf = [0u8; 64];
    let mut total = 0usize;
    let mut aa_ms = 0u32;
    let t0 = time::now_us();
    while time::now_us().wrapping_sub(t0) < 2_500_000 {
        let mut tmp = [0u8; 32];
        let n = link.read(&mut tmp);
        for &b in &tmp[..n] {
            if b == 0xAA && aa_ms == 0 {
                aa_ms = (time::now_us().wrapping_sub(t0) / 1000) as u32;
            }
            if total < rx_buf.len() {
                rx_buf[total] = b;
            }
            total += 1;
        }
        // Stop shortly after receiving a full AA-framed ready packet.
        if aa_ms != 0 && total >= 8 {
            Timer::after(Duration::from_millis(50)).await;
            let n2 = link.read(&mut tmp);
            for &b in &tmp[..n2] {
                if total < rx_buf.len() {
                    rx_buf[total] = b;
                }
                total += 1;
            }
            break;
        }
        Timer::after(Duration::from_millis(5)).await;
    }
    let (sta, _ctl, rem, run_flag, peak) = link.regs();
    let rx_err = link.rx_errors;
    bt::down(link);

    r.set(0, total as u32);
    r.set(1, aa_ms);
    r.set(2, rx_err);
    r.set(3, u32::from_le_bytes([rx_buf[0], rx_buf[1], rx_buf[2], rx_buf[3]]));
    r.set(4, u32::from_le_bytes([rx_buf[4], rx_buf[5], rx_buf[6], rx_buf[7]]));
    r.set(5, u32::from_le_bytes([rx_buf[8], rx_buf[9], rx_buf[10], rx_buf[11]]));
    r.set(6, u32::from_le_bytes([rx_buf[12], rx_buf[13], rx_buf[14], rx_buf[15]]));
    r.set(7, sta);
    r.set(8, (rem & 0xFFFF) | ((peak & 0x7FFF) << 16) | (u32::from(run_flag) << 31));

    let mut msg = log::LineBuf::new();
    msg.push_str("rx=")
        .push_u32(total as u32)
        .push_str(" aa_ms=")
        .push_u32(aa_ms)
        .push_str(" err=")
        .push_u32(rx_err)
        .push_str(" w0=")
        .push_hex(u32::from_le_bytes([rx_buf[0], rx_buf[1], rx_buf[2], rx_buf[3]]))
        .push_str(" w1=")
        .push_hex(u32::from_le_bytes([rx_buf[4], rx_buf[5], rx_buf[6], rx_buf[7]]));
    msg.emit();

    let pass = aa_ms != 0;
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
