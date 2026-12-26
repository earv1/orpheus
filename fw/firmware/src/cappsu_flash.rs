//! Cappsu 2-phase USB `devchan` firmware updater (`#[cfg(feature = "cappsu")]`).
//!
//! Writes a raw `firmware.bin` image to Cappsu's active NAND slot (Block 2048,
//! row `0x080000`) safely without ever overwriting Block 2048 while the demand
//! pager is active:
//!
//! 1. **Phase 1 (staging, pager active)**:
//!    - `OP_BEGIN(total_bytes, expected_crc32)` erases staging Block 2050
//!      (`row 0x080200`) and initializes the 8 KiB page staging buffer
//!      (reusing `audio::POOL.ring[..8192]`, adding minimal `.bss`).
//!    - `OP_WRITE(chunk_seq, data)` appends up to 1024 B chunks into the 8 KiB
//!      page buffer and programs each completed page (plus final `0xFF`-padded
//!      page) to Block 2050 via `atj2157_hal::nand::program_page_dma`.
//!    - `OP_COMMIT(total_bytes, expected_crc32)` reads back all staged pages
//!      from Block 2050, verifies IEEE CRC32 with 0 ECC errors, sets
//!      `COMMIT_PENDING`, and returns `true` so the USB status stage completes
//!      cleanly. On any mismatch or ECC error, Block 2048 is never touched.
//!
//! 2. **Phase 2 (atomic commit, 100% resident SRAM0)**:
//!    - `usbdev::supervisor()` sees `commit_pending()`, waits 50 ms for the
//!      USB status stage to finish, soft-detaches USB, and calls
//!      [`execute_commit`].
//!    - [`execute_commit`] disables all interrupts (`PRIMASK`) and disables
//!      the demand-pager MPU (`pager::disable`), then erases Block 2048,
//!      copies pages `0..num_pages` from Block 2050 -> Block 2048, reads back
//!      and verifies Block 2048's CRC32 (retrying once on failure), and triggers
//!      a clean WDT reset (`wdt::reboot(Target::Normal)`).
//!    - Every function and constant reachable from [`execute_commit`] lives in
//!      `.text.resident.*` / `.rodata.resident.*` (zero paged references).

use core::sync::atomic::{AtomicBool, Ordering};

use atj2157_hal::{nand, pager, wdt};
use orpheus_proto::devchan::nand_flash::{
    ACTIVE_BLOCK, CHUNK_MAX, Error, MAX_IMAGE_BYTES, OP_ABORT, OP_BEGIN, OP_COMMIT, OP_WRITE, PAGE_SIZE,
    PAGES_PER_BLOCK, STAGE_BLOCK, State, Status, decode_args,
};

const ACTIVE_ROW: u32 = ACTIVE_BLOCK * PAGES_PER_BLOCK;
const STAGE_ROW: u32 = STAGE_BLOCK * PAGES_PER_BLOCK;

const _: () = assert!(ACTIVE_BLOCK == 2048 && ACTIVE_ROW == 0x08_0000);
const _: () = assert!(STAGE_BLOCK == 2050 && STAGE_ROW == 0x08_0200);
const _: () = assert!(ACTIVE_BLOCK >= nand::SAFE_BLOCK_MIN && ACTIVE_BLOCK <= nand::SAFE_BLOCK_MAX);
const _: () = assert!(STAGE_BLOCK >= nand::SAFE_BLOCK_MIN && STAGE_BLOCK <= nand::SAFE_BLOCK_MAX);

/// Resident copy of Cappsu's NAND geometry so `execute_commit` never reads
/// paged `.rodata`.
#[unsafe(link_section = ".rodata.resident.cappsu_flash")]
static NAND_CFG: nand::Config = nand::Config::CAPPSU_MICRON_8GB;

struct FlashState {
    state: State,
    error: Error,
    total_bytes: u32,
    expected_crc32: u32,
    received: u32,
    page_idx: u32,
    page_fill: usize,
    last_crc32: u32,
}

impl FlashState {
    const fn new() -> Self {
        Self {
            state: State::Idle,
            error: Error::None,
            total_bytes: 0,
            expected_crc32: 0,
            received: 0,
            page_idx: 0,
            page_fill: 0,
            last_crc32: 0,
        }
    }
}

/// Accessed only from the USB task (and read once in `execute_commit` before
/// disabling interrupts).
static mut STATE: FlashState = FlashState::new();

/// Set once Block 2050 is verified and `OP_COMMIT` has accepted; observed by
/// `usbdev::supervisor()`.
static COMMIT_PENDING: AtomicBool = AtomicBool::new(false);

/// Whether the USB supervisor should wait for the EP0 status stage and run
/// [`execute_commit`].
pub fn commit_pending() -> bool {
    COMMIT_PENDING.load(Ordering::Acquire)
}

/// Handle `REQ_NAND_FLASH` OUT in the USB task.
pub fn usb_out(op: u16, index: u16, data: &[u8]) -> bool {
    match op {
        OP_BEGIN => on_begin(data),
        OP_WRITE => on_write(index, data),
        OP_COMMIT => on_commit(data),
        OP_ABORT => on_abort(),
        _ => false,
    }
}

/// Fill `REQ_NAND_FLASH` IN status (16 bytes).
pub fn usb_status(out: &mut [u8]) -> usize {
    // SAFETY: USB task exclusively mutates `STATE`.
    let s = unsafe { &*(&raw const STATE) };
    let st = Status {
        state: s.state,
        error: s.error,
        received: s.received,
        total_bytes: s.total_bytes,
        crc32: s.last_crc32,
    };
    let bytes = st.to_bytes();
    let n = out.len().min(bytes.len());
    out[..n].copy_from_slice(&bytes[..n]);
    n
}

fn on_begin(data: &[u8]) -> bool {
    // SAFETY: USB task exclusively owns `STATE`.
    let s = unsafe { &mut *(&raw mut STATE) };
    if COMMIT_PENDING.load(Ordering::Acquire)
        || crate::audio::PLAYING.load(Ordering::Acquire)
        || crate::audio::uploading()
    {
        s.error = Error::Busy;
        return false;
    }
    let Some((total_bytes, expected_crc32)) = decode_args(data) else {
        s.state = State::Failed;
        s.error = Error::BadArgs;
        return false;
    };
    if total_bytes == 0 || total_bytes > MAX_IMAGE_BYTES {
        s.state = State::Failed;
        s.error = Error::BadArgs;
        return false;
    }

    // Erase staging Block 2050 with maskable interrupts off so no IRQ or LCD
    // DMA collides with the NAND bus / DMA channel 0.
    let erased = critical_section::with(|_| nand::erase_block(&NAND_CFG, STAGE_BLOCK));
    if erased.is_err() {
        s.state = State::Failed;
        s.error = Error::EraseFailed;
        return false;
    }

    *s = FlashState {
        state: State::Staging,
        error: Error::None,
        total_bytes,
        expected_crc32,
        received: 0,
        page_idx: 0,
        page_fill: 0,
        last_crc32: 0,
    };
    true
}

fn on_write(index: u16, data: &[u8]) -> bool {
    // SAFETY: USB task exclusively owns `STATE`.
    let s = unsafe { &mut *(&raw mut STATE) };
    if s.state != State::Staging {
        s.error = Error::State;
        return false;
    }
    if data.is_empty() || data.len() > CHUNK_MAX {
        s.state = State::Failed;
        s.error = Error::BadArgs;
        return false;
    }
    let expected_off = u32::from(index) * (CHUNK_MAX as u32);
    if expected_off != s.received {
        s.error = Error::Sequence;
        return false;
    }
    let Some(new_received) = s.received.checked_add(data.len() as u32) else {
        s.state = State::Failed;
        s.error = Error::BadArgs;
        return false;
    };
    if new_received > s.total_bytes || s.page_fill + data.len() > PAGE_SIZE {
        s.state = State::Failed;
        s.error = Error::BadArgs;
        return false;
    }

    // SAFETY: `on_begin` verified `!PLAYING` and `!uploading()` in devchan mode;
    // the borrow ends before returning from this synchronous USB handler.
    let buf = unsafe { crate::audio::cappsu_flash_buf() };
    buf[s.page_fill..s.page_fill + data.len()].copy_from_slice(data);
    s.page_fill += data.len();
    s.received = new_received;

    if s.page_fill == PAGE_SIZE || s.received == s.total_bytes {
        if s.page_fill < PAGE_SIZE {
            buf[s.page_fill..PAGE_SIZE].fill(0xFF);
        }
        let row = STAGE_ROW + s.page_idx;
        let prog = critical_section::with(|_| {
            // SAFETY: `buf` is 8-byte-aligned 8 KiB in SRAM0; DMA0 is idle.
            unsafe { nand::program_page_dma(&NAND_CFG, row, buf.as_ptr() as u32) }
        });
        if prog.is_err() {
            s.state = State::Failed;
            s.error = Error::ProgramFailed;
            return false;
        }
        s.page_idx += 1;
        s.page_fill = 0;
    }

    if s.received == s.total_bytes {
        s.state = State::Staged;
    }
    true
}

fn on_commit(data: &[u8]) -> bool {
    // SAFETY: USB task exclusively owns `STATE`.
    let s = unsafe { &mut *(&raw mut STATE) };
    if s.state != State::Staged {
        s.error = Error::State;
        return false;
    }
    let Some((total_bytes, expected_crc32)) = decode_args(data) else {
        s.error = Error::BadArgs;
        return false;
    };
    if total_bytes != s.total_bytes || expected_crc32 != s.expected_crc32 {
        s.error = Error::BadArgs;
        return false;
    }

    s.state = State::Verifying;
    // SAFETY: same as `on_write`; synchronous verification in the USB task.
    let buf_ptr = unsafe { crate::audio::cappsu_flash_buf().as_mut_ptr() };

    let mut rem = total_bytes;
    let mut page = 0u32;
    let mut crc = 0xFFFF_FFFFu32;
    while rem > 0 {
        wdt::feed();
        let res = critical_section::with(|_| read_full_page_resident(&NAND_CFG, STAGE_ROW + page, buf_ptr as u32));
        if let Err(e) = res {
            s.state = State::Failed;
            s.error = if e == nand::Error::EccUncorrectable { Error::EccError } else { Error::ReadFailed };
            return false;
        }
        let take = if rem > PAGE_SIZE as u32 { PAGE_SIZE } else { rem as usize };
        crc = crc32_update_resident(crc, buf_ptr, take);
        rem -= take as u32;
        page += 1;
    }

    let got_crc = !crc;
    s.last_crc32 = got_crc;
    if got_crc != expected_crc32 {
        s.state = State::Failed;
        s.error = Error::CrcMismatch;
        return false;
    }

    s.state = State::Committing;
    s.error = Error::None;
    COMMIT_PENDING.store(true, Ordering::Release);
    true
}

fn on_abort() -> bool {
    if COMMIT_PENDING.load(Ordering::Acquire) {
        return false;
    }
    // SAFETY: USB task exclusively owns `STATE`.
    unsafe {
        *(&raw mut STATE) = FlashState::new();
    }
    true
}

// ------------------------------------------------------------------ resident Phase 2

/// Bitwise IEEE 802.3 CRC32 update, 100% resident SRAM0 (zero tables, zero panics).
#[inline(never)]
#[unsafe(link_section = ".text.resident.cappsu_flash")]
fn crc32_update_resident(mut crc: u32, ptr: *const u8, len: usize) -> u32 {
    let mut i = 0usize;
    while i < len {
        // SAFETY: caller guarantees `ptr` is valid for `len` bytes in SRAM0.
        let b = unsafe { *ptr.add(i) };
        crc ^= u32::from(b);
        let mut bit = 0u32;
        while bit < 8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
            bit += 1;
        }
        i += 1;
    }
    crc
}

/// Read one full 8 KiB NAND page (8 × 1 KiB sectors) into `dst`, 100% resident SRAM0.
#[inline(never)]
#[unsafe(link_section = ".text.resident.cappsu_flash")]
fn read_full_page_resident(cfg: &nand::Config, row: u32, dst: u32) -> Result<(), nand::Error> {
    let sectors = cfg.sectors_per_page();
    let sec_bytes = cfg.sector_bytes();
    let mut s = 0u32;
    while s < sectors {
        // SAFETY: `dst` points to an 8 KiB 4-byte-aligned SRAM0 buffer; DMA0 is idle.
        unsafe { nand::read_sector_dma(cfg, row, s, dst + s * sec_bytes)? };
        s += 1;
    }
    Ok(())
}

/// Erase Block 2048, copy `num_pages` from Block 2050 -> Block 2048, and verify
/// Block 2048's CRC32 with 0 ECC errors. 100% resident SRAM0.
#[inline(never)]
#[unsafe(link_section = ".text.resident.cappsu_flash")]
fn copy_and_verify_2048(total_bytes: u32, expected_crc32: u32, buf_ptr: *mut u8) -> bool {
    let num_pages = (total_bytes + (PAGE_SIZE as u32 - 1)) >> 13;
    if num_pages == 0 || num_pages > PAGES_PER_BLOCK {
        return false;
    }

    wdt::feed();
    if nand::erase_block(&NAND_CFG, ACTIVE_BLOCK).is_err() {
        return false;
    }

    let mut page = 0u32;
    while page < num_pages {
        wdt::feed();
        if read_full_page_resident(&NAND_CFG, STAGE_ROW + page, buf_ptr as u32).is_err() {
            return false;
        }
        // SAFETY: `buf_ptr` holds the 8 KiB page in SRAM0; interrupts & pager are off.
        if unsafe { nand::program_page_dma(&NAND_CFG, ACTIVE_ROW + page, buf_ptr as u32) }.is_err() {
            return false;
        }
        page += 1;
    }

    // Read back Block 2048 and verify CRC32 with 0 ECC errors.
    let mut rem = total_bytes;
    let mut p = 0u32;
    let mut crc = 0xFFFF_FFFFu32;
    while rem > 0 {
        wdt::feed();
        if read_full_page_resident(&NAND_CFG, ACTIVE_ROW + p, buf_ptr as u32).is_err() {
            return false;
        }
        let take = if rem > PAGE_SIZE as u32 { PAGE_SIZE } else { rem as usize };
        crc = crc32_update_resident(crc, buf_ptr, take);
        rem -= take as u32;
        p += 1;
    }
    (!crc) == expected_crc32
}

/// Atomic Phase 2 commit: disables all interrupts and the demand pager, copies
/// verified Block 2050 -> Block 2048 (retrying once on failure), and triggers
/// a clean WDT reset. Never returns.
///
/// Must have zero paged `.text` or `.rodata` references in its transitive closure.
#[inline(never)]
#[unsafe(link_section = ".text.resident.cappsu_flash")]
pub fn execute_commit() -> ! {
    // SAFETY: `STATE` and `audio::POOL` live in SRAM0.
    let (total_bytes, expected_crc32) = unsafe {
        let s = &*(&raw const STATE);
        (s.total_bytes, s.expected_crc32)
    };
    let buf_ptr = unsafe { crate::audio::cappsu_flash_buf().as_mut_ptr() };

    // Disable all maskable interrupts (PRIMASK = 1) and demand-pager MPU.
    // From here on we never return to paged code.
    // SAFETY: we are entering the non-returning resident commit path; masking
    // all IRQs via PRIMASK guarantees no ISR or DMA callback can touch NAND/LCD.
    unsafe { core::arch::asm!("cpsid i", options(nomem, nostack, preserves_flags)) };
    pager::disable();

    let mut attempt = 0u32;
    while attempt < 2 {
        wdt::feed();
        if copy_and_verify_2048(total_bytes, expected_crc32, buf_ptr) {
            break;
        }
        attempt += 1;
    }

    wdt::reboot(wdt::Target::Normal)
}
