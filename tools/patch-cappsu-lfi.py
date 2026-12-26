#!/usr/bin/env python3
"""Offline Cappsu LFI Copy 0 patcher for the KER_INIT.BIN cold-boot hook.

Patches `KER_INIT.BIN` inside a raw/repaired 24 MiB Cappsu LFI image:
  1. Verifies the LFI magic (`0x0FF0AA55`), header checksum (`+0x1FE`),
     directory checksum (`+0x10`), and `KER_INIT.BIN` file checksum before
     modifying anything.
  2. Verifies `KER_INIT.BIN` starts with `bl 0x108172` (`00 f0 b7 f8`) and
     has 412 zero bytes at `0x864..0xA00`.
  3. Patches `KER_INIT.BIN[0..4]` to `bl 0x108864` (`00 f0 30 fc`) and writes
     `ker-init-hook.bin` (<= 412 bytes) at `KER_INIT.BIN[0x864..]`.
  4. Recomputes the 32-bit word-sum checksum of `KER_INIT.BIN`, the 32-bit
     word-sum directory checksum (`0x200..0x2000`), and the 16-bit halfword-sum
     LFI header checksum (`0x000..0x1FE`), then re-validates every entry.
  5. Writes the patched LFI image and (optionally) the patched 2 MiB Logical
     Block 0 (`--block0-out`), which contains both the LFI header and
     `KER_INIT.BIN`.
"""

import argparse
import pathlib
import struct
import sys

LFI_MAGIC = 0x0FF0AA55
DIR_OFF = 0x200
DIR_LEN = 0x1E00
BLOCK_BYTES = 256 * 8192  # 2 MiB (CAPPSU_MICRON_8GB)

KER_INIT_ORIG_BL = bytes.fromhex("00f0b7f8")   # 0x108000: bl 0x108172
KER_INIT_HOOK_BL = bytes.fromhex("00f030fc")   # 0x108000: bl 0x108864
KER_INIT_HOOK_OFF = 0x864
KER_INIT_HOOK_MAX = 0xA00 - KER_INIT_HOOK_OFF  # 412 bytes


def checksum16(buf: bytes | bytearray | memoryview) -> int:
    n = len(buf) & ~1
    return sum(struct.unpack_from(f"<{n // 2}H", buf, 0)) & 0xFFFF


def checksum32(buf: bytes | bytearray | memoryview) -> int:
    n = len(buf) & ~3
    return sum(struct.unpack_from(f"<{n // 4}I", buf, 0)) & 0xFFFFFFFF


def verify_lfi(buf: bytes | bytearray) -> tuple[int, int, int]:
    """Verify LFI header, directory, and all file checksums.

    Returns `(ker_dir_off, ker_file_off, ker_file_len)`.
    """
    if len(buf) < 0x2000:
        raise ValueError(f"LFI too small: {len(buf)} bytes")

    magic = struct.unpack_from("<I", buf, 0)[0]
    if magic != LFI_MAGIC:
        raise ValueError(f"bad LFI magic: {magic:#010x} (expected {LFI_MAGIC:#010x})")

    hdr_want = struct.unpack_from("<H", buf, 0x1FE)[0]
    hdr_got = checksum16(memoryview(buf)[:0x1FE])
    if hdr_want != hdr_got:
        raise ValueError(f"bad LFI header checksum: stored={hdr_want:#06x} computed={hdr_got:#06x}")

    dir_want = struct.unpack_from("<I", buf, 0x10)[0]
    dir_got = checksum32(memoryview(buf)[DIR_OFF : DIR_OFF + DIR_LEN])
    if dir_want != dir_got:
        raise ValueError(f"bad LFI dir checksum: stored={dir_want:#010x} computed={dir_got:#010x}")

    ker_info = None
    for off in range(DIR_OFF, DIR_OFF + DIR_LEN, 0x20):
        if buf[off] == 0:
            break
        name = bytes(buf[off : off + 11]).decode("ascii", errors="replace")
        sec, size, csum_want = struct.unpack_from("<II4xI", buf, off + 0x10)
        file_off = sec << 9
        if file_off + size > len(buf):
            raise ValueError(f"entry {name!r} at {off:#x} exceeds LFI size")
        csum_got = checksum32(memoryview(buf)[file_off : file_off + size])
        if csum_want != csum_got:
            raise ValueError(
                f"bad checksum for {name!r}: stored={csum_want:#010x} computed={csum_got:#010x}"
            )
        if name == "KER_INITBIN":
            ker_info = (off, file_off, size)

    if ker_info is None:
        raise ValueError("KER_INITBIN entry not found in LFI directory")
    return ker_info


def patch_lfi(lfi_bytes: bytes, hook_bytes: bytes) -> bytearray:
    if not hook_bytes:
        raise ValueError("hook binary is empty")
    if len(hook_bytes) > KER_INIT_HOOK_MAX:
        raise ValueError(
            f"hook binary too large: {len(hook_bytes)} bytes (max {KER_INIT_HOOK_MAX})"
        )

    buf = bytearray(lfi_bytes)
    ker_dir_off, ker_off, ker_len = verify_lfi(buf)

    if ker_len != 0xA00:
        raise ValueError(f"unexpected KER_INIT.BIN size: {ker_len:#x} (expected 0xa00)")
    if ker_off + ker_len > BLOCK_BYTES:
        raise ValueError(
            f"KER_INIT.BIN ({ker_off:#x}..{ker_off + ker_len:#x}) is not inside Logical Block 0"
        )

    orig_bl = bytes(buf[ker_off : ker_off + 4])
    if orig_bl != KER_INIT_ORIG_BL:
        raise ValueError(
            f"unexpected KER_INIT.BIN[0..4]: {orig_bl.hex()} (expected {KER_INIT_ORIG_BL.hex()})"
        )

    tail = buf[ker_off + KER_INIT_HOOK_OFF : ker_off + ker_len]
    if any(b != 0 for b in tail):
        raise ValueError("KER_INIT.BIN[0x864..0xA00] is not all zeros (already patched?)")

    # Apply entry branch + hook body.
    buf[ker_off : ker_off + 4] = KER_INIT_HOOK_BL
    buf[ker_off + KER_INIT_HOOK_OFF : ker_off + KER_INIT_HOOK_OFF + len(hook_bytes)] = hook_bytes

    # Recompute KER_INIT.BIN checksum, directory checksum, and header checksum.
    ker_csum = checksum32(memoryview(buf)[ker_off : ker_off + ker_len])
    struct.pack_into("<I", buf, ker_dir_off + 0x1C, ker_csum)

    dir_csum = checksum32(memoryview(buf)[DIR_OFF : DIR_OFF + DIR_LEN])
    struct.pack_into("<I", buf, 0x10, dir_csum)

    hdr_csum = checksum16(memoryview(buf)[:0x1FE])
    struct.pack_into("<H", buf, 0x1FE, hdr_csum)

    # Full post-patch verification.
    verify_lfi(buf)
    return buf


def main() -> int:
    ap = argparse.ArgumentParser(description="Patch Cappsu LFI Copy 0 with ker-init-hook.")
    ap.add_argument("lfi_in", type=pathlib.Path, help="Input stock LFI image (e.g. lfi_repaired.bin)")
    ap.add_argument("hook_bin", type=pathlib.Path, help="Compiled ker-init-hook.bin (<= 412 bytes)")
    ap.add_argument("lfi_out", type=pathlib.Path, help="Output patched LFI image")
    ap.add_argument(
        "--block0-out",
        type=pathlib.Path,
        default=None,
        help="Optional output path for patched 2 MiB Logical Block 0",
    )
    args = ap.parse_args()

    lfi_bytes = args.lfi_in.read_bytes()
    hook_bytes = args.hook_bin.read_bytes()
    patched = patch_lfi(lfi_bytes, hook_bytes)

    args.lfi_out.write_bytes(patched)
    print(f"Wrote patched LFI ({len(patched)} bytes) to {args.lfi_out}")

    if args.block0_out is not None:
        if len(patched) < BLOCK_BYTES:
            raise ValueError(f"patched LFI shorter than 1 block ({len(patched)} < {BLOCK_BYTES})")
        args.block0_out.write_bytes(patched[:BLOCK_BYTES])
        print(f"Wrote patched Logical Block 0 ({BLOCK_BYTES} bytes) to {args.block0_out}")

    return 0


if __name__ == "__main__":
    sys.exit(main())
