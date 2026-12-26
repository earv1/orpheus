//! Parallel NAND controller (`0xC015_0000`), read-only resident driver.
//!
//! Ported from `actions_flash/payload_arm/nandread.c` for the ATJ2157 hardware
//! NAND controller with 24-bit BCH ECC and DMA channel 0 (the pager's channel).
//!
//! Because parallel NAND shares `GPIO 0–8, 10–11` with the 8080 LCD bus (and
//! `GPIO 17` with `LRADC6`), every transaction saves the shared MFP registers,
//! switches them to NAND function 1, performs the DMA transfer, and restores
//! them before returning.

use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};

use atj2157_pac::{Reg, cmu};

use crate::dma;

const NAND_BASE: usize = 0xC015_0000;
const DMA_BASE: usize = 0xC007_0000;
const RMU_MRCR0: Reg = Reg::at(0xC000_0000);
const CMU_NANDCLK: Reg = Reg::at(0xC000_1010);
const GPIO_MFP_BASE: usize = 0xC01C_0004;

const fn nand_reg(off: usize) -> Reg {
    Reg::at(NAND_BASE + off)
}

const fn dma0_reg(off: usize) -> Reg {
    Reg::at(DMA_BASE + 0x100 + off)
}

/// Shared GPIO MFP offsets from `0xC01C_0004`:
/// GPIO 0..=12 (13 pins), GPIO 16 (RB), GPIO 17 (DQS / LRADC6).
const MFP_OFFSETS: [usize; 15] = [
    0x00, 0x04, 0x08, 0x0C, 0x10, 0x14, 0x18, 0x1C, // GPIO 0..7 (D0..D7)
    0x20, 0x24, // GPIO 8 (ALE), GPIO 9 (CLE)
    0x28, 0x2C, // GPIO 10 (RE), GPIO 11 (WE)
    0x30, // GPIO 12 (CE1)
    0x40, // GPIO 16 (RB)
    0x44, // GPIO 17 (DQS / LRADC6)
];

/// NAND geometry & ECC parameters (matches `mbrec` bytes 5..16).
#[derive(Clone, Copy, Debug)]
pub struct Config {
    /// 512-byte sectors per page (`psize >> 9`).
    pub psec: u8,
    /// Row address bytes (3 for 8 GB Micron MLC).
    pub row_bytes: u8,
    /// ECC parity bytes per ECC sector (42 for 24-bit BCH).
    pub ecc_bytes: u8,
    /// Read granularity in 256-byte units (4 = 1024 B).
    pub rsize_units: u8,
    /// ECC strength in bits (24 for 24-bit BCH).
    pub ecc_bits: u8,
    /// Read command mode (0 = standard 0x00/0x30 + 0x05/0xE0).
    pub read_mode: u8,
    /// Toggle/DDR mode flag (0 = async SDR).
    pub cmd_fe: u8,
    /// Pages per erase block (256 = 2 MiB blocks).
    pub pages_per_block: u16,
    /// Main data bytes per page (8192 = 8 KiB).
    pub page_size: u16,
}

impl Config {
    /// Micron 8 GB MLC NAND (`2C 88 04 4B A9`) geometry from Cappsu `mbrec.bin`.
    pub const CAPPSU_MICRON_8GB: Self = Self {
        psec: 16,
        row_bytes: 3,
        ecc_bytes: 42,
        rsize_units: 4,
        ecc_bits: 24,
        read_mode: 0,
        cmd_fe: 0,
        pages_per_block: 256,
        page_size: 8192,
    };

    #[must_use]
    pub const fn sector_bytes(&self) -> u32 {
        (self.rsize_units as u32) << 8
    }

    #[must_use]
    pub const fn udata_bytes(&self) -> u32 {
        if self.ecc_bits > 12 { 4 } else { 2 }
    }

    #[must_use]
    pub const fn sectors_per_page(&self) -> u32 {
        if self.rsize_units == 4 {
            (self.psec as u32) >> 1
        } else {
            self.psec as u32
        }
    }
}

/// First physical NAND block allowed for erase/program operations.
/// Blocks `0..502` hold vendor bootloaders (`mbrec`, `brec`), FTL/LFI, and
/// calibration data and must never be modified.
pub const SAFE_BLOCK_MIN: u32 = 502;
/// Last physical NAND block allowed for erase/program operations.
/// Blocks `3900+` are reserved for bad-block management / end-of-chip margin.
pub const SAFE_BLOCK_MAX: u32 = 3899;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Timeout,
    DmaTimeout,
    EccUncorrectable,
    InvalidSector,
    UnsupportedMode,
    /// Block index outside `SAFE_BLOCK_MIN..=SAFE_BLOCK_MAX`.
    Refused,
    /// NAND status register bit 0 (FAIL) set after erase or program.
    ProgramFailed,
}

/// Row address currently latched in the NAND chip's internal page register.
static CACHED_ROW: AtomicU32 = AtomicU32::new(u32::MAX);
static CACHED_VALID: AtomicBool = AtomicBool::new(false);

#[inline(always)]
fn spin_delay(mut n: u32) {
    while n != 0 {
        core::hint::spin_loop();
        n -= 1;
    }
}

#[unsafe(link_section = ".text.resident.nand")]
fn wait_bits(reg: Reg, mask: u32, val: u32, loops: u32) -> bool {
    let mut n = loops.saturating_mul(2180);
    while n != 0 {
        if (reg.read() & mask) == val {
            return true;
        }
        n -= 1;
    }
    false
}

#[unsafe(link_section = ".text.resident.nand")]
fn nand_clean() {
    nand_reg(0x00).clear_bits(1);
    nand_reg(0x00).set_bits(1);
    let _ = wait_bits(nand_reg(0x04), 1 << 31, 0, 100);
}

struct SavedMfp {
    mfp: [u32; 15],
    lcd_cs_was_low: bool,
}

#[unsafe(link_section = ".text.resident.nand")]
fn acquire_pins(cmd_fe: u8) -> SavedMfp {
    crate::lcm::wait_dma_idle();
    // Deselect the LCD panel (CESEL = 1 -> CS high) while NAND owns the
    // shared 8080 bus (GPIO 0..8, 10..11) so NAND commands/data are not
    // clocked into the panel controller.
    let lcd_on = (cmu::CLKEN0.read() & cmu::clken0::LCD) != 0;
    let lcd_ctl = Reg::at(0xC01A_0000);
    let lcd_cs_was_low = if lcd_on {
        let was_low = (lcd_ctl.read() & (1 << 28)) == 0;
        lcd_ctl.set_bits(1 << 28);
        was_low
    } else {
        false
    };
    let mut saved = [0u32; 15];
    for (i, &off) in MFP_OFFSETS.iter().enumerate() {
        saved[i] = Reg::at(GPIO_MFP_BASE + off).read();
    }

    // Drive levels matching nandread.c `nand_power(3, 2, 1)`.
    let a0 = (3 << 12) | 1;
    let a1 = (2 << 12) | 1;
    let a2 = (1 << 12) | 1;
    for i in 0..8 {
        Reg::at(GPIO_MFP_BASE + MFP_OFFSETS[i]).write(a1);
    }
    Reg::at(GPIO_MFP_BASE + MFP_OFFSETS[8]).write(a2);
    Reg::at(GPIO_MFP_BASE + MFP_OFFSETS[9]).write(a2);
    Reg::at(GPIO_MFP_BASE + MFP_OFFSETS[10]).write(a0);
    Reg::at(GPIO_MFP_BASE + MFP_OFFSETS[11]).write(a0);
    Reg::at(GPIO_MFP_BASE + MFP_OFFSETS[12]).write(a2);
    Reg::at(GPIO_MFP_BASE + MFP_OFFSETS[13]).write(a2 | 0x100);
    if cmd_fe != 0 {
        Reg::at(GPIO_MFP_BASE + MFP_OFFSETS[14]).write(a0 | 0x200);
    }

    SavedMfp { mfp: saved, lcd_cs_was_low }
}

#[unsafe(link_section = ".text.resident.nand")]
fn release_pins(saved: SavedMfp) {
    for (i, &off) in MFP_OFFSETS.iter().enumerate() {
        Reg::at(GPIO_MFP_BASE + off).write(saved.mfp[i]);
    }
    if saved.lcd_cs_was_low {
        Reg::at(0xC01A_0000).clear_bits(1 << 28);
    }
}

/// Set the NAND controller clock divider (`CMU_NANDCLK`).
#[unsafe(link_section = ".text.resident.nand")]
pub fn set_clock(word: u32) {
    CMU_NANDCLK.write(word);
}

/// Initialise the parallel NAND controller and reset the NAND chip.
///
/// Leaves GPIO MFP pins restored to their previous state (LCD / LRADC6).
#[unsafe(link_section = ".text.resident.nand")]
pub fn init() {
    CACHED_VALID.store(false, Ordering::Relaxed);
    cmu::CLKEN0.set_bits(cmu::clken0::DMA | 0x2); // DMA + NAND clock enable
    CMU_NANDCLK.write(0x10);

    // Reset NAND controller only (bit 1); do not reset DMA (bit 0).
    RMU_MRCR0.clear_bits(0x2);
    spin_delay(128);
    RMU_MRCR0.set_bits(0x2);
    spin_delay(128);

    let saved = acquire_pins(0);

    nand_reg(0x08).clear_bits(0xF0);
    nand_reg(0x38).modify(|v| (v & !0x1C) | 0x9C);
    nand_reg(0x00).set_bits(0x100);
    nand_clean();

    // Select CE0 and issue NAND Reset (0xFF).
    nand_reg(0x00).modify(|v| (v & !0x78) | 0x09);
    nand_reg(0x20).write(0xFF);
    nand_reg(0x24).write(0x62);
    nand_reg(0x38).set_bits(1);
    let _ = wait_bits(nand_reg(0x04), 1 << 31, 0, 100);
    let _ = wait_bits(nand_reg(0x04), 2, 2, 2);
    spin_delay(2560);

    nand_clean();
    release_pins(saved);
}

/// Read one ECC sector (1024 bytes for `CAPPSU_MICRON_8GB`) from `(row_addr, sector_idx)`
/// into `dst_cpu` (SRAM0, SRAM2, or SRAM3) using DMA channel 0.
///
/// # Safety
/// - `dst_cpu` must point to at least `cfg.sector_bytes()` writable, 4-byte-aligned
///   bytes in SRAM0/2/3 that nothing else accesses during the transfer.
/// - DMA channel 0 must be idle (the pager's exclusive channel).
/// - No LCD DMA transfer may be in flight on the shared 8080 bus.
#[unsafe(link_section = ".text.resident.nand")]
pub unsafe fn read_sector_dma(
    cfg: &Config,
    row_addr: u32,
    sector_idx: u32,
    dst_cpu: u32,
) -> Result<(), Error> {
    if cfg.read_mode >= 3 {
        return Err(Error::UnsupportedMode);
    }
    if sector_idx >= cfg.sectors_per_page() {
        return Err(Error::InvalidSector);
    }

    let rsize = cfg.sector_bytes();
    let udata_size = cfg.udata_bytes();

    let saved = acquire_pins(cfg.cmd_fe);

    // Ensure CE0 selected and controller enabled.
    nand_reg(0x00).modify(|v| (v & !0x78) | 0x09);

    if cfg.cmd_fe == 0 {
        nand_reg(0x00).clear_bits(0x3000);
        nand_reg(0x5C).write(0);
    } else {
        nand_reg(0x00).modify(|v| (v & !0x3000) | 0x2000);
        nand_reg(0x5C).write(0x8401_1085);
    }

    nand_reg(0x18).write(row_addr);
    nand_reg(0x14).write(0);
    nand_reg(0x08).modify(|v| (v & !0x70) | (((cfg.row_bytes as u32) - 1) << 4));
    // Clear sector count (bits 11:8) and direction/start (bits 1:0), enable
    // hardware randomizer (bit 7) and BCH ECC (bit 2).
    nand_reg(0x38).modify(|v| (v & !0xF03) | 0x84);
    nand_reg(0x08).clear_bits(0x303);

    if cfg.ecc_bits == 0 {
        nand_reg(0x38).clear_bits(4);
    }
    if cfg.ecc_bits > 12 {
        let mut tmp = ((cfg.ecc_bits as u32) + 7) >> 4;
        if tmp > 3 {
            tmp = 3;
        }
        nand_reg(0x08).set_bits(tmp | 0x100);
    }
    nand_reg(0x0C).write(udata_size << 8);

    // Issue page read (0x00..0x30) only if this row isn't already latched in the NAND chip.
    let need_page_load =
        !CACHED_VALID.load(Ordering::Relaxed) || CACHED_ROW.load(Ordering::Relaxed) != row_addr;
    if need_page_load {
        if cfg.read_mode == 1 {
            nand_reg(0x20).write(0x0030_00A2);
            nand_reg(0x24).write(0x0062_6C60);
        } else {
            nand_reg(0x20).write(0x3000);
            nand_reg(0x24).write(0x626C);
        }
        nand_reg(0x38).modify(|v| (v & !2) | 1);
        if !wait_bits(nand_reg(0x04), 1 << 31, 0, 100) || !wait_bits(nand_reg(0x04), 2, 2, 100) {
            CACHED_VALID.store(false, Ordering::Relaxed);
            nand_clean();
            release_pins(saved);
            return Err(Error::Timeout);
        }
        CACHED_ROW.store(row_addr, Ordering::Relaxed);
        CACHED_VALID.store(true, Ordering::Relaxed);
    }

    // Random column read (0x05..0xE0) for the requested 1 KiB ECC sector.
    let data_col = sector_idx * rsize;
    let spare_col = (cfg.page_size as u32) + sector_idx * (udata_size + (cfg.ecc_bytes as u32));
    let coladdr = data_col | (spare_col << 16);
    nand_reg(0x14).write(coladdr);

    nand_reg(0x20).write(0xE005_E005);
    let cmd_cfg = match cfg.read_mode {
        2 => 0x5141,
        1 => 0x717C_616C,
        _ => 0x7174_6164,
    };
    nand_reg(0x24).write(cmd_cfg);
    nand_reg(0x38).modify(|v| (v & !2) | 1);

    // DMA channel 0: NAND FIFO (0xC015_0010, SRC_FIXED | src=0x18) -> SRAM.
    dma0_reg(0x00).write(0x98);
    dma0_reg(0x08).write((NAND_BASE + 0x10) as u32);
    dma0_reg(0x10).write(dma::dma_addr(dst_cpu));
    dma0_reg(0x18).write(rsize);
    dma0_reg(0x04).set_bits(1);

    let nand_ok = wait_bits(nand_reg(0x04), 1 << 31, 0, 100);
    let dma_ok = wait_bits(dma0_reg(0x04), 1, 0, 100);

    let mut result = Ok(());
    if !nand_ok || !dma_ok {
        CACHED_VALID.store(false, Ordering::Relaxed);
        // Reset NAND controller on DMA hang.
        RMU_MRCR0.clear_bits(0x2);
        spin_delay(128);
        RMU_MRCR0.set_bits(0x2);
        spin_delay(128);
        nand_reg(0x08).clear_bits(0xF0);
        nand_reg(0x38).modify(|v| (v & !0x1C) | 0x0C);
        nand_reg(0x00).set_bits(0x100);
        nand_clean();
        nand_reg(0x00).modify(|v| (v & !0x78) | 0x09);
        dma0_reg(0x04).clear_bits(1);
        result = Err(Error::DmaTimeout);
    } else if (nand_reg(0x04).read() & 0x3F_0000) == 0x3F_0000 {
        result = Err(Error::EccUncorrectable);
    }

    nand_clean();
    release_pins(saved);
    result
}

/// Invalidate the cached NAND row address (e.g. after reset or clock change).
#[unsafe(link_section = ".text.resident.nand")]
pub fn invalidate_cache() {
    CACHED_VALID.store(false, Ordering::Relaxed);
}
/// Poll NAND Read Status (`0x70`) until bit 6 (Ready) is set.
///
/// Mirrors `brec0` (`0x6822..0x68e2`): switches temporarily to PIO mode
/// (`bsel = 0`, ECC/randomizer/start cleared) and restores `0x0C`, `0x38`, and
/// `0x00` before returning the 8-bit NAND status byte.
#[unsafe(link_section = ".text.resident.nand")]
fn poll_status() -> Result<u8, Error> {
    let saved_38 = nand_reg(0x38).read();
    let saved_0c = nand_reg(0x0C).read();

    nand_reg(0x38).clear_bits(0x1F);
    nand_reg(0x00).clear_bits(0x100);
    nand_reg(0x0C).write(2);

    let mut status = Err(Error::Timeout);
    for _ in 0..200_000u32 {
        nand_reg(0x20).write(0x70);
        nand_reg(0x24).write(0x61);
        nand_reg(0x38).modify(|v| (v & !3) | 1);
        if !wait_bits(nand_reg(0x04), 1 << 31, 0, 2) || !wait_bits(nand_reg(0x04), 0x10, 0x10, 2) {
            break;
        }
        let st = (nand_reg(0x10).read() & 0xFF) as u8;
        if (st & 0x40) != 0 {
            status = Ok(st);
            break;
        }
    }

    nand_reg(0x0C).write(saved_0c);
    nand_reg(0x38).write(saved_38);
    nand_reg(0x00).set_bits(0x100);
    status
}

/// Erase one physical NAND block (`block * cfg.pages_per_block` row address).
///
/// Enforces the hard-coded safety guard `SAFE_BLOCK_MIN..=SAFE_BLOCK_MAX`
/// (`502..=3899`) to protect vendor bootloaders and end-of-chip reserved blocks.
#[unsafe(link_section = ".text.resident.nand")]
pub fn erase_block(cfg: &Config, block: u32) -> Result<(), Error> {
    if !(SAFE_BLOCK_MIN..=SAFE_BLOCK_MAX).contains(&block) {
        return Err(Error::Refused);
    }
    CACHED_VALID.store(false, Ordering::Relaxed);

    let row_addr = block * u32::from(cfg.pages_per_block);
    let saved = acquire_pins(cfg.cmd_fe);

    // Select CE0 and enable controller.
    nand_reg(0x00).modify(|v| (v & !0x78) | 0x09);
    nand_reg(0x08).modify(|v| (v & !0x70) | (((cfg.row_bytes as u32) - 1) << 4));
    nand_reg(0x18).write(row_addr);
    // 0x60 (Block Erase Setup) + rowaddr -> 0xD0 (Block Erase Confirm).
    nand_reg(0x20).write(0x0000_D060);
    nand_reg(0x24).write(0x0000_6068);
    nand_reg(0x38).modify(|v| (v & !2) | 1);

    let result = if !wait_bits(nand_reg(0x04), 1 << 31, 0, 20)
        || !wait_bits(nand_reg(0x04), 2, 2, 200)
    {
        Err(Error::Timeout)
    } else {
        match poll_status() {
            Ok(st) if (st & 0x01) == 0 => Ok(()),
            Ok(_) => Err(Error::ProgramFailed),
            Err(e) => Err(e),
        }
    };

    nand_clean();
    release_pins(saved);
    result
}

/// Program one full NAND page (`cfg.page_size` bytes = 8 KiB on Cappsu) at
/// `row_addr` from `src_cpu` (SRAM0, SRAM2, or SRAM3) using DMA channel 0,
/// hardware randomizer (`NAND_REG(0x38)` bit 7), and 24-bit BCH ECC.
///
/// Enforces the hard-coded safety guard `SAFE_BLOCK_MIN..=SAFE_BLOCK_MAX`
/// (`502..=3899`) on `row_addr / cfg.pages_per_block`.
///
/// # Safety
/// - `src_cpu` must point to at least `cfg.page_size` readable, 4-byte-aligned
///   bytes in SRAM0/2/3 that remain valid for the duration of the DMA transfer.
/// - DMA channel 0 must be idle.
/// - No LCD DMA transfer may be in flight on the shared 8080 bus.
#[unsafe(link_section = ".text.resident.nand")]
pub unsafe fn program_page_dma(cfg: &Config, row_addr: u32, src_cpu: u32) -> Result<(), Error> {
    if cfg.read_mode >= 3 {
        return Err(Error::UnsupportedMode);
    }
    if cfg.pages_per_block == 0 {
        return Err(Error::Refused);
    }
    let block = row_addr / u32::from(cfg.pages_per_block);
    if !(SAFE_BLOCK_MIN..=SAFE_BLOCK_MAX).contains(&block) {
        return Err(Error::Refused);
    }
    CACHED_VALID.store(false, Ordering::Relaxed);

    let sectors = cfg.sectors_per_page();
    let udata_size = cfg.udata_bytes();
    let saved = acquire_pins(cfg.cmd_fe);

    // Select CE0 and enable controller.
    nand_reg(0x00).modify(|v| (v & !0x78) | 0x09);

    if cfg.cmd_fe == 0 {
        nand_reg(0x00).clear_bits(0x3000);
        nand_reg(0x5C).write(0);
    } else {
        nand_reg(0x00).modify(|v| (v & !0x3000) | 0x2000);
        nand_reg(0x5C).write(0x8401_1085);
    }

    // OOB user-data words written alongside each ECC sector (0xFF = benign/erased).
    nand_reg(0x4C).write(0xFFFF_FFFF);
    nand_reg(0x50).write(0xFFFF_FFFF);

    nand_reg(0x08).modify(|v| (v & !0x70) | (((cfg.row_bytes as u32) - 1) << 4));
    nand_reg(0x08).clear_bits(0x303);
    if cfg.ecc_bits > 12 {
        let mut tmp = ((cfg.ecc_bits as u32) + 7) >> 4;
        if tmp > 3 {
            tmp = 3;
        }
        nand_reg(0x08).set_bits(tmp | 0x100);
    }
    nand_reg(0x0C).write(udata_size << 8);

    // Configure hardware randomizer (bit 7), BCH ECC (bit 2), and multi-sector
    // count `(sectors - 1) << 8` matching `brec0` (`0x63b4..0x63fe`).
    let ecc_rand = if cfg.ecc_bits == 0 { 0x80 } else { 0x84 };
    nand_reg(0x38).modify(|v| (v & !0xF03) | ecc_rand | ((sectors - 1) << 8));

    nand_reg(0x18).write(row_addr);
    // Low 16 bits = data_col (0), high 16 bits = spare_col (page_size = 8192).
    nand_reg(0x14).write(u32::from(cfg.page_size) << 16);

    // Page program FSM sequence from `brec0` (`0x63dc..0x63fe`):
    //   0x80 (Serial Data Input) + col/row
    //   0x85 / 0x85 (Random Data Input for data & spare/ECC per sector)
    //   0x10 (Page Program Confirm)
    nand_reg(0x20).write(0x0000_0080);
    nand_reg(0x24).write(0x0000_006C);
    nand_reg(0x28).write(0x0000_8585);
    nand_reg(0x2C).write(0x0000_7565);
    nand_reg(0x30).write(0x0000_0010);
    nand_reg(0x34).write(0x0000_0060);

    // Start FSM in write direction (bit 1 = write, bit 0 = start).
    nand_reg(0x38).set_bits(0x03);

    // DMA channel 0: SRAM -> NAND FIFO (0xC015_0010, DST_FIXED | dst=0x18 -> 0x9800).
    dma0_reg(0x00).write(0x9800);
    dma0_reg(0x08).write(dma::dma_addr(src_cpu));
    dma0_reg(0x10).write((NAND_BASE + 0x10) as u32);
    dma0_reg(0x18).write(u32::from(cfg.page_size));
    dma0_reg(0x04).set_bits(1);

    let dma_ok = wait_bits(dma0_reg(0x04), 1, 0, 20);
    let nand_ok = wait_bits(nand_reg(0x04), 1 << 31, 0, 20);

    let result = if !dma_ok || !nand_ok {
        // Reset NAND controller on DMA hang.
        RMU_MRCR0.clear_bits(0x2);
        spin_delay(128);
        RMU_MRCR0.set_bits(0x2);
        spin_delay(128);
        nand_reg(0x08).clear_bits(0xF0);
        nand_reg(0x38).modify(|v| (v & !0xF1F) | 0x9C);
        nand_reg(0x00).set_bits(0x100);
        nand_clean();
        nand_reg(0x00).modify(|v| (v & !0x78) | 0x09);
        dma0_reg(0x04).clear_bits(1);
        Err(Error::DmaTimeout)
    } else if !wait_bits(nand_reg(0x04), 2, 2, 100) {
        Err(Error::Timeout)
    } else {
        match poll_status() {
            Ok(st) if (st & 0x01) == 0 => Ok(()),
            Ok(_) => Err(Error::ProgramFailed),
            Err(e) => Err(e),
        }
    };

    // Restore sector count (bits 11:8) and direction/start (bits 1:0) to 0.
    nand_reg(0x38).clear_bits(0xF03);
    nand_clean();
    release_pins(saved);
    result
}
