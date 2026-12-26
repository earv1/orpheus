#!/usr/bin/env python3
"""Cross-platform Cappsu USB devchan firmware flasher (Block 2050 -> Block 2048).

Flashes a raw Cappsu `firmware.bin` image over Orpheus USB devchan
(VID 0x1209, PID 0x0001, REQ_NAND_FLASH = 0x0E) using the 2-phase safe staging
protocol defined in `crates/orpheus-proto/src/devchan.rs`:

  1. BEGIN(total_bytes, crc32)  — erases staging Block 2050 (row 0x080200).
  2. WRITE(seq, chunk[<=1024])  — streams image into Block 2050 (8 KiB pages).
  3. COMMIT(total_bytes, crc32) — firmware verifies Block 2050 CRC32 with 0 ECC
                                  errors, acknowledges USB, then runs a 100%
                                  resident-SRAM atomic copy Block 2050 -> 2048
                                  and triggers a clean WDT reset.

Only external dependency: pyusb (`usb.core`, `usb.util`).
Run with `--self-test` to verify wire encoding, chunking, progress rendering,
and a mock end-to-end flash offline without hardware or pyusb.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import os
from pathlib import Path
import struct
import sys
import time
from typing import Any, Callable
import zlib

DEV_VID = 0x1209
DEV_PID = 0x0001

# USB control request types (host <-> device, vendor, device recipient).
BM_REQ_OUT_VENDOR_DEV = 0x40
BM_REQ_IN_VENDOR_DEV = 0xC0

# Orpheus devchan vendor requests (crates/orpheus-proto/src/devchan.rs).
REQ_INFO = 0x01
REQ_NAND_FLASH = 0x0E

# REQ_NAND_FLASH sub-operations (wValue).
OP_BEGIN = 0x0000
OP_WRITE = 0x0001
OP_COMMIT = 0x0002
OP_ABORT = 0x0003

# Protocol limits matching orpheus_proto::devchan::nand_flash.
CHUNK_MAX = 1024
PAGE_SIZE = 8192
PAGES_PER_BLOCK = 256
MAX_IMAGE_BYTES = PAGES_PER_BLOCK * PAGE_SIZE  # 2 MiB (2,097,152 B)
STATUS_LEN = 16

STATE_NAMES: dict[int, str] = {
    0: "idle",
    1: "staging",
    2: "staged",
    3: "verifying",
    4: "committing",
    5: "failed",
}

ERROR_NAMES: dict[int, str] = {
    0: "none",
    1: "busy",
    2: "bad-args",
    3: "state",
    4: "sequence",
    5: "erase-failed",
    6: "program-failed",
    7: "read-failed",
    8: "ecc-error",
    9: "crc-mismatch",
}


@dataclass(frozen=True)
class FlashStatus:
    state: int
    error: int
    received: int
    total_bytes: int
    crc32: int

    @property
    def state_name(self) -> str:
        return STATE_NAMES.get(self.state, f"unknown({self.state})")

    @property
    def error_name(self) -> str:
        return ERROR_NAMES.get(self.error, f"unknown({self.error})")


def encode_args(total_bytes: int, expected_crc32: int) -> bytes:
    """Pack `(total_bytes, expected_crc32)` as 8 little-endian bytes."""
    if not (0 <= total_bytes <= 0xFFFF_FFFF):
        raise ValueError(f"total_bytes out of u32 range: {total_bytes}")
    if not (0 <= expected_crc32 <= 0xFFFF_FFFF):
        raise ValueError(f"expected_crc32 out of u32 range: {expected_crc32}")
    return struct.pack("<II", total_bytes, expected_crc32)


def decode_status(raw: bytes | bytearray | memoryview) -> FlashStatus:
    """Decode the 16-byte `REQ_NAND_FLASH` IN status payload."""
    buf = bytes(raw)
    if len(buf) < STATUS_LEN:
        raise ValueError(f"short status payload: expected {STATUS_LEN} bytes, got {len(buf)}")
    state, error, _reserved, received, total_bytes, crc32 = struct.unpack("<BBHIII", buf[:STATUS_LEN])
    return FlashStatus(
        state=state,
        error=error,
        received=received,
        total_bytes=total_bytes,
        crc32=crc32,
    )


def compute_crc32(data: bytes) -> int:
    """Compute standard IEEE 802.3 CRC32 (matches firmware bitwise CRC32)."""
    return zlib.crc32(data) & 0xFFFF_FFFF


def iter_chunks(data: bytes, chunk_size: int = CHUNK_MAX):
    """Yield `(seq, chunk)` pairs for `OP_WRITE`."""
    if not (1 <= chunk_size <= CHUNK_MAX):
        raise ValueError(f"chunk_size must be in 1..={CHUNK_MAX}, got {chunk_size}")
    seq = 0
    for off in range(0, len(data), chunk_size):
        yield seq, data[off : off + chunk_size]
        seq += 1


def format_progress(sent: int, total: int, elapsed_s: float, width: int = 30) -> str:
    """Render a single-line transfer progress bar with speed and ETA."""
    pct = (sent / total) if total > 0 else 1.0
    pct = max(0.0, min(1.0, pct))
    filled = int(round(pct * width))
    bar = "#" * filled + "-" * (width - filled)
    rate_kbs = (sent / 1024.0 / elapsed_s) if elapsed_s > 1e-6 else 0.0
    if rate_kbs > 1e-3 and sent < total:
        eta_s = (total - sent) / 1024.0 / rate_kbs
        eta_str = f"ETA {eta_s:4.1f}s"
    else:
        eta_str = "ETA  0.0s"
    return (
        f"[{bar}] {pct * 100:5.1f}% "
        f"{sent / 1024.0:7.1f}/{total / 1024.0:.1f} KiB "
        f"({rate_kbs:6.1f} KiB/s, {eta_str})"
    )


def validate_image(data: bytes) -> int:
    """Validate firmware image size and return its IEEE CRC32."""
    if len(data) == 0:
        raise ValueError("firmware image is empty (0 bytes)")
    if len(data) > MAX_IMAGE_BYTES:
        raise ValueError(
            f"firmware image is too large: {len(data)} bytes (max {MAX_IMAGE_BYTES} bytes = 2 MiB)"
        )
    return compute_crc32(data)


def read_info(dev: Any, timeout_ms: int = 1000) -> str | None:
    """Best-effort `REQ_INFO` summary string."""
    try:
        raw = bytes(dev.ctrl_transfer(BM_REQ_IN_VENDOR_DEV, REQ_INFO, 0, 0, 256, timeout=timeout_ms))
    except Exception:
        return None
    if len(raw) < 16:
        return None
    # Layout: proto(u8), target(u8), build_len(u8), ..., ASCII build string.
    text = raw.decode("ascii", errors="ignore")
    printable = "".join(ch for ch in text if 32 <= ord(ch) <= 126).strip()
    return printable or f"{len(raw)} bytes"


def read_status(dev: Any, timeout_ms: int = 2000) -> FlashStatus:
    """Query the 16-byte `REQ_NAND_FLASH` status from the device."""
    raw = dev.ctrl_transfer(BM_REQ_IN_VENDOR_DEV, REQ_NAND_FLASH, 0, 0, STATUS_LEN, timeout=timeout_ms)
    return decode_status(raw)


def send_flash_out(
    dev: Any,
    op: int,
    index: int = 0,
    payload: bytes = b"",
    timeout_ms: int = 5000,
) -> None:
    """Send one `REQ_NAND_FLASH` OUT control transfer."""
    dev.ctrl_transfer(BM_REQ_OUT_VENDOR_DEV, REQ_NAND_FLASH, op, index, payload, timeout=timeout_ms)


def abort_best_effort(dev: Any) -> None:
    """Best-effort `OP_ABORT` to return device to idle on host error/interrupt."""
    try:
        send_flash_out(dev, OP_ABORT, 0, b"", timeout_ms=1000)
    except Exception:
        pass


def flash_device(
    dev: Any,
    image: bytes,
    *,
    progress_cb: Callable[[int, int, float], None] | None = None,
    begin_timeout_ms: int = 10_000,
    write_timeout_ms: int = 5_000,
    commit_timeout_ms: int = 15_000,
) -> tuple[int, FlashStatus]:
    """Execute the full 2-phase Block 2050 -> Block 2048 flash on `dev`.

    Returns `(crc32, final_status_before_commit_reboot)`.
    """
    crc32 = validate_image(image)
    total = len(image)
    args_payload = encode_args(total, crc32)

    # Phase 1a: BEGIN (erases Block 2050).
    try:
        send_flash_out(dev, OP_BEGIN, 0, args_payload, timeout_ms=begin_timeout_ms)
    except Exception as exc:
        st = _try_status(dev)
        raise RuntimeError(f"OP_BEGIN failed: {exc}{_fmt_status(st)}") from exc

    st = read_status(dev)
    if st.state != 1 or st.error != 0:
        raise RuntimeError(f"unexpected status after OP_BEGIN: state={st.state_name} error={st.error_name}")

    # Phase 1b: WRITE chunks into Block 2050.
    t0 = time.monotonic()
    sent = 0
    try:
        for seq, chunk in iter_chunks(image, CHUNK_MAX):
            send_flash_out(dev, OP_WRITE, seq, chunk, timeout_ms=write_timeout_ms)
            sent += len(chunk)
            if progress_cb is not None:
                progress_cb(sent, total, time.monotonic() - t0)
    except KeyboardInterrupt:
        abort_best_effort(dev)
        raise
    except Exception as exc:
        st = _try_status(dev)
        abort_best_effort(dev)
        raise RuntimeError(f"OP_WRITE failed at {sent}/{total} bytes: {exc}{_fmt_status(st)}") from exc

    st = read_status(dev)
    if st.state != 2 or st.error != 0 or st.received != total:
        abort_best_effort(dev)
        raise RuntimeError(
            f"unexpected status after OP_WRITE: state={st.state_name} "
            f"error={st.error_name} received={st.received}/{total}"
        )

    # Phase 2: COMMIT (verifies Block 2050 CRC32 + 0 ECC, then resident copy to 2048 + reboot).
    try:
        send_flash_out(dev, OP_COMMIT, 0, args_payload, timeout_ms=commit_timeout_ms)
    except Exception as exc:
        st = _try_status(dev)
        raise RuntimeError(f"OP_COMMIT failed (Block 2048 untouched): {exc}{_fmt_status(st)}") from exc

    return crc32, st


def _try_status(dev: Any) -> FlashStatus | None:
    try:
        return read_status(dev, timeout_ms=1000)
    except Exception:
        return None


def _fmt_status(st: FlashStatus | None) -> str:
    if st is None:
        return ""
    return (
        f" [device state={st.state_name} error={st.error_name} "
        f"received={st.received}/{st.total_bytes} crc=0x{st.crc32:08X}]"
    )


def find_orpheus_device(vid: int = DEV_VID, pid: int = DEV_PID) -> Any | None:
    """Locate a live Orpheus USB devchan device via pyusb."""
    try:
        import usb.core  # type: ignore[import-not-found]
    except ImportError as exc:
        raise RuntimeError(
            "pyusb is required to talk to hardware (install with `pip install pyusb`)"
        ) from exc
    return usb.core.find(idVendor=vid, idProduct=pid)


def wait_for_reenumeration(
    find_fn: Callable[[], Any | None],
    *,
    timeout_s: float = 20.0,
    poll_s: float = 0.25,
    sleep_fn: Callable[[float], None] = time.sleep,
    clock_fn: Callable[[], float] = time.monotonic,
) -> Any | None:
    """Wait for the device to disconnect for reboot and re-enumerate."""
    deadline = clock_fn() + timeout_s
    saw_disconnect = False
    while clock_fn() < deadline:
        dev = find_fn()
        if dev is None:
            saw_disconnect = True
        elif saw_disconnect:
            return dev
        sleep_fn(poll_s)
    # Fallback: if disconnect happened faster than our first poll, return whatever is present.
    return find_fn()


# ------------------------------------------------------------------ self-test


class _MockCappsuDevice:
    """In-memory mock of the Cappsu firmware's REQ_NAND_FLASH state machine."""

    def __init__(self, *, fail_commit_crc: bool = False) -> None:
        self.fail_commit_crc = fail_commit_crc
        self.state = 0
        self.error = 0
        self.total_bytes = 0
        self.expected_crc32 = 0
        self.received = 0
        self.last_crc32 = 0
        self.stage_block = bytearray()
        self.active_block = bytearray()
        self.committed = False

    def ctrl_transfer(
        self,
        bmRequestType: int,
        bRequest: int,
        wValue: int,
        wIndex: int,
        data_or_wLength: Any,
        timeout: int = 1000,
    ) -> bytes:
        del timeout
        if bRequest == REQ_INFO and bmRequestType == BM_REQ_IN_VENDOR_DEV:
            return b"\x01\x02" + b"orpheus-cappsu-mock".ljust(30, b"\x00")
        if bRequest != REQ_NAND_FLASH:
            raise OSError(f"unsupported request 0x{bRequest:02X}")

        if bmRequestType == BM_REQ_IN_VENDOR_DEV:
            return struct.pack(
                "<BBHIII",
                self.state,
                self.error,
                0,
                self.received,
                self.total_bytes,
                self.last_crc32,
            )

        if bmRequestType != BM_REQ_OUT_VENDOR_DEV:
            raise OSError(f"unexpected bmRequestType 0x{bmRequestType:02X}")

        payload = bytes(data_or_wLength)
        if wValue == OP_BEGIN:
            if len(payload) != 8:
                self.state, self.error = 5, 1
                raise OSError("STALL: bad args")
            total, crc = struct.unpack("<II", payload)
            if total == 0 or total > MAX_IMAGE_BYTES:
                self.state, self.error = 5, 1
                raise OSError("STALL: bad size")
            self.total_bytes = total
            self.expected_crc32 = crc
            self.received = 0
            self.last_crc32 = 0
            self.stage_block = bytearray()
            self.state, self.error = 1, 0
            return b""

        if wValue == OP_WRITE:
            if self.state != 1:
                self.error = 2
                raise OSError("STALL: bad state")
            if wIndex * CHUNK_MAX != self.received:
                self.error = 3
                raise OSError("STALL: bad sequence")
            if len(payload) == 0 or len(payload) > CHUNK_MAX or self.received + len(payload) > self.total_bytes:
                self.state, self.error = 5, 1
                raise OSError("STALL: bad chunk")
            self.stage_block.extend(payload)
            self.received += len(payload)
            if self.received == self.total_bytes:
                self.state = 2
            return b""

        if wValue == OP_COMMIT:
            if self.state != 2 or len(payload) != 8:
                self.error = 3
                raise OSError("STALL: bad commit state")
            total, crc = struct.unpack("<II", payload)
            got = compute_crc32(bytes(self.stage_block))
            if self.fail_commit_crc:
                got ^= 1
            self.last_crc32 = got
            if total != self.total_bytes or crc != self.expected_crc32 or got != crc:
                self.state, self.error = 5, 9
                raise OSError("STALL: crc mismatch")
            self.state, self.error = 4, 0
            # Simulate atomic resident copy Block 2050 -> Block 2048.
            self.active_block = bytearray(self.stage_block)
            self.committed = True
            return b""

        if wValue == OP_ABORT:
            self.state, self.error = 0, 0
            self.received = 0
            return b""

        raise OSError(f"unknown op 0x{wValue:04X}")


def run_self_test() -> int:
    """Run offline self-tests for wire protocol, chunking, progress, and mock flash."""
    # 1. Wire roundtrip.
    args = encode_args(0x0018_7000, 0xCAFE_BABE)
    assert args == bytes([0x00, 0x70, 0x18, 0x00, 0xBE, 0xBA, 0xFE, 0xCA]), args
    raw_status = struct.pack("<BBHIII", 2, 0, 0, 16384, 32768, 0x1234_5678)
    st = decode_status(raw_status)
    assert st == FlashStatus(state=2, error=0, received=16384, total_bytes=32768, crc32=0x1234_5678)
    assert st.state_name == "staged" and st.error_name == "none"

    # 2. Image validation bounds.
    for bad in (b"", b"\x00" * (MAX_IMAGE_BYTES + 1)):
        try:
            validate_image(bad)
            raise AssertionError("expected ValueError for invalid image size")
        except ValueError:
            pass

    # 3. Chunking (non-multiple of 1024 and non-multiple of 8192).
    sample = bytes((i * 37 + 13) & 0xFF for i in range(19_500))
    chunks = list(iter_chunks(sample))
    assert len(chunks) == 20
    assert chunks[0][0] == 0 and len(chunks[0][1]) == 1024
    assert chunks[-1][0] == 19 and len(chunks[-1][1]) == 19_500 - 19 * 1024
    assert b"".join(c for _, c in chunks) == sample

    # 4. Progress bar formatting.
    bar = format_progress(9750, 19_500, 0.5, width=20)
    assert "50.0%" in bar and "KiB/s" in bar and "ETA" in bar, bar

    # 5. Mock end-to-end 2-phase flash.
    dev = _MockCappsuDevice()
    updates: list[int] = []
    crc, st = flash_device(dev, sample, progress_cb=lambda s, t, e: updates.append(s))
    assert crc == compute_crc32(sample)
    assert st.state == 2 and st.received == len(sample)
    assert dev.committed is True
    assert bytes(dev.active_block) == sample
    assert updates[-1] == len(sample)

    # 6. Mock CRC mismatch on COMMIT leaves Block 2048 untouched.
    bad_dev = _MockCappsuDevice(fail_commit_crc=True)
    try:
        flash_device(bad_dev, sample)
        raise AssertionError("expected RuntimeError on CRC mismatch")
    except RuntimeError as exc:
        assert "crc-mismatch" in str(exc), str(exc)
    assert bad_dev.committed is False
    assert len(bad_dev.active_block) == 0

    # 7. Re-enumeration wait logic (disconnect -> reconnect).
    seq_iter = iter([object(), None, None, "reconnected"])
    now = [0.0]

    def fake_sleep(dt: float) -> None:
        now[0] += dt

    got = wait_for_reenumeration(
        lambda: next(seq_iter, "reconnected"),
        timeout_s=5.0,
        poll_s=0.1,
        sleep_fn=fake_sleep,
        clock_fn=lambda: now[0],
    )
    assert got == "reconnected", got

    print("cappsu_flash_usb.py --self-test: PASS (7/7 checks)")
    return 0


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="Flash a Cappsu firmware.bin over Orpheus USB devchan (Block 2050 -> Block 2048)."
    )
    p.add_argument("firmware", nargs="?", type=Path, help="Path to Cappsu firmware.bin image (<= 2 MiB)")
    p.add_argument("--vid", type=lambda x: int(x, 0), default=DEV_VID, help="USB VID (default: 0x1209)")
    p.add_argument("--pid", type=lambda x: int(x, 0), default=DEV_PID, help="USB PID (default: 0x0001)")
    p.add_argument("--dry-run", action="store_true", help="Validate image and probe device without flashing")
    p.add_argument("--no-wait", action="store_true", help="Do not wait for USB re-enumeration after commit")
    p.add_argument(
        "--reboot-timeout",
        type=float,
        default=20.0,
        help="Seconds to wait for device re-enumeration after commit (default: 20)",
    )
    p.add_argument("--self-test", action="store_true", help="Run offline protocol and mock-flash self-test")
    return p.parse_args(argv)


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    if args.self_test:
        return run_self_test()

    if args.firmware is None:
        print("error: missing firmware image path (or pass --self-test)", file=sys.stderr)
        return 2

    if not args.firmware.is_file():
        print(f"error: firmware file not found: {args.firmware}", file=sys.stderr)
        return 2

    image = args.firmware.read_bytes()
    try:
        crc32 = validate_image(image)
    except ValueError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2

    pages = (len(image) + PAGE_SIZE - 1) // PAGE_SIZE
    print(f"Image:  {args.firmware} ({len(image)} bytes, {pages} NAND pages, CRC32=0x{crc32:08X})")

    dev = find_orpheus_device(args.vid, args.pid)
    if dev is None:
        print(
            f"error: Orpheus USB devchan device ({args.vid:04x}:{args.pid:04x}) not found",
            file=sys.stderr,
        )
        return 1

    info = read_info(dev)
    if info:
        print(f"Device: {info}")

    if args.dry_run:
        st = read_status(dev)
        print(f"Dry-run OK (device flash state={st.state_name}, error={st.error_name})")
        return 0

    is_tty = sys.stdout.isatty()
    last_print = [0.0]

    def on_progress(sent: int, total: int, elapsed: float) -> None:
        now = time.monotonic()
        if sent < total and (now - last_print[0]) < 0.08:
            return
        last_print[0] = now
        line = format_progress(sent, total, elapsed)
        if is_tty:
            print(f"\rStaging -> Block 2050: {line}", end="", flush=True)
        elif sent == total:
            print(f"Staging -> Block 2050: {line}")

    print("Phase 1: Erasing Block 2050 and staging firmware...")
    t_start = time.monotonic()
    try:
        flash_device(dev, image, progress_cb=on_progress)
    except KeyboardInterrupt:
        if is_tty:
            print()
        print("Aborted by user (Block 2048 untouched).", file=sys.stderr)
        return 130
    except Exception as exc:
        if is_tty:
            print()
        print(f"error: {exc}", file=sys.stderr)
        return 1

    if is_tty:
        print()
    elapsed = time.monotonic() - t_start
    print(f"Phase 2: Block 2050 verified (CRC32=0x{crc32:08X}); commit -> Block 2048 + reboot accepted ({elapsed:.2f}s).")

    if args.no_wait:
        return 0

    print(f"Waiting up to {args.reboot_timeout:.0f}s for device to reboot and re-enumerate...")
    new_dev = wait_for_reenumeration(
        lambda: find_orpheus_device(args.vid, args.pid),
        timeout_s=args.reboot_timeout,
    )
    if new_dev is None:
        print("warning: timed out waiting for re-enumeration; check device display.", file=sys.stderr)
        return 1

    new_info = read_info(new_dev)
    if new_info:
        print(f"Re-enumerated OK: {new_info}")
    else:
        print("Re-enumerated OK.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
