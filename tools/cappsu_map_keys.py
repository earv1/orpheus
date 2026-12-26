#!/usr/bin/env python3
"""Interactive Cappsu 72GB LRADC6 button-mapping tool over Orpheus USB devchan.

Connects to a live Orpheus device (VID 0x1209, PID 0x0001), peeks the PMU
LRADC6_DATA register (0xC0010064, 10-bit ADC), guides the user through each
physical button, cross-checks against the stock KEY.DRV thresholds, writes
/tmp/cappsu-keys.json, and prints a ready-to-paste Rust ladder table for
crates/orpheus-input/src/lib.rs.

Only external dependency: pyusb (`usb.core`, `usb.util`).
Run with `--self-test` to verify threshold matching and formatting offline.
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import statistics
import struct
import sys
import time
from typing import Any

DEV_VID = 0x1209
DEV_PID = 0x0001

# Developer channel EP0 vendor IN requests (crates/orpheus-proto/src/devchan.rs).
BM_REQ_IN_VENDOR_DEV = 0xC0  # DIR=IN (0x80) | TYPE=VENDOR (0x40) | RECIP=DEVICE (0x00)
REQ_INFO = 0x01
REQ_PEEK = 0x0A

# ATJ2157 PMU LRADC6_DATA register (PMU base 0xC0010000 + 0x64), 10-bit value.
LRADC6_DATA_ADDR = 0xC0010064
LRADC_MASK = 0x3FF
# ATJ2157 PMU ONOFF_CTL register (PMU base 0xC0010000 + 0x2C), bit 1 = power key level.
ONOFF_CTL_ADDR = 0xC001002C
ONOFF_PRESS_MASK = 1 << 1

# Stock Cappsu KEY.DRV nominal ADC counts on LRADC6.
STOCK_THRESHOLDS = [54, 134, 242, 347, 434, 550]
STOCK_WARN_DELTA = 25

DEFAULT_BUTTONS: list[tuple[str, str]] = [
    ("Play/OK", "Key::Ok"),
    ("Back/Menu", "Key::Back"),
    ("Up/Vol+", "Key::Up"),
    ("Down/Vol-", "Key::Down"),
    ("Prev", "Key::Prev"),
    ("Next", "Key::Next"),
]

VALID_RUST_KEYS = [
    "Key::Ok",
    "Key::Back",
    "Key::Menu",
    "Key::Up",
    "Key::Down",
    "Key::Prev",
    "Key::Next",
    "Key::VolUp",
    "Key::VolDown",
]


def peek_u32(dev: Any, addr: int, timeout_ms: int = 1000) -> int:
    """Read one 32-bit little-endian word from `addr` via devchan REQ_PEEK."""
    w_value = addr & 0xFFFF
    w_index = (addr >> 16) & 0xFFFF
    data = dev.ctrl_transfer(BM_REQ_IN_VENDOR_DEV, REQ_PEEK, w_value, w_index, 4, timeout=timeout_ms)
    if len(data) != 4:
        raise RuntimeError(f"short REQ_PEEK reply at 0x{addr:08X}: got {len(data)} bytes")
    return struct.unpack("<I", bytes(data))[0]


def read_lradc6(dev: Any) -> int:
    """Return the 10-bit LRADC6 reading (0..=1023)."""
    return peek_u32(dev, LRADC6_DATA_ADDR) & LRADC_MASK


def read_power(dev: Any) -> bool:
    """Return True while the PMU ONOFF/power button (ONOFF_CTL bit 1) is pressed."""
    return (peek_u32(dev, ONOFF_CTL_ADDR) & ONOFF_PRESS_MASK) != 0


def read_info(dev: Any, timeout_ms: int = 1000) -> dict[str, Any] | None:
    """Best-effort REQ_INFO banner check."""
    try:
        data = bytes(dev.ctrl_transfer(BM_REQ_IN_VENDOR_DEV, REQ_INFO, 0, 0, 32, timeout=timeout_ms))
        if len(data) < 16:
            return None
        version, layout, personality, uptime_ms, battery_mv, flags = struct.unpack_from("<HBBIIH", data, 0)
        build_id = data[16:32].split(b"\x00", 1)[0].decode("ascii", errors="replace")
        return {
            "version": version,
            "layout": layout,
            "personality": personality,
            "uptime_ms": uptime_ms,
            "battery_mv": battery_mv,
            "flags": flags,
            "build_id": build_id,
        }
    except Exception:
        return None


def connect_device() -> Any:
    """Locate and return the live Orpheus USB device (1209:0001)."""
    try:
        import usb.core  # type: ignore[import-not-found]
    except ImportError as exc:
        raise SystemExit("pyusb is required (install with `pip install pyusb` or distro python-pyusb).") from exc

    dev = usb.core.find(idVendor=DEV_VID, idProduct=DEV_PID)
    if dev is None:
        raise SystemExit(
            f"Orpheus device {DEV_VID:04x}:{DEV_PID:04x} not found over USB. "
            "Check cable, udev permissions, and that development firmware is running."
        )
    return dev


def median_int(values: list[int]) -> int:
    """Integer median matching Rust integer rounding."""
    if not values:
        raise ValueError("cannot compute median of empty sample list")
    return int(round(statistics.median(values)))


def match_stock_threshold(value: int, stock: list[int] = STOCK_THRESHOLDS) -> tuple[int, int, int]:
    """Return (stock_index, nearest_stock_value, signed_delta) for an ADC value."""
    best_idx = 0
    best_val = stock[0]
    best_abs = abs(value - best_val)
    for idx, nominal in enumerate(stock[1:], start=1):
        diff = abs(value - nominal)
        if diff < best_abs:
            best_idx = idx
            best_val = nominal
            best_abs = diff
    return best_idx, best_val, value - best_val


def compute_upper_bounds(entries: list[dict[str, Any]], idle: int) -> list[tuple[int, str, str, int]]:
    """Sort captured buttons by ascending ADC median and compute exclusive upper bounds.

    Returns a list of `(upper_bound, rust_key, label, median)` tuples.
    Midpoints between adjacent buttons use `(a + b) // 2`; the top button uses
    `min((last + idle) // 2, last + 100)`, matching `crates/orpheus-input/src/lib.rs`.
    """
    ordered = sorted(entries, key=lambda e: e["median"])
    bounds: list[tuple[int, str, str, int]] = []
    for i, entry in enumerate(ordered):
        cur = int(entry["median"])
        if i + 1 < len(ordered):
            nxt = int(ordered[i + 1]["median"])
            hi = (cur + nxt) // 2
        else:
            hi = min((cur + idle) // 2, cur + 100)
        bounds.append((hi, str(entry["rust_key"]), str(entry["label"]), cur))
    return bounds


def format_rust_ladder(bounds: list[tuple[int, str, str, int]]) -> str:
    """Format the ready-to-paste LADDER6 Rust array for crates/orpheus-input/src/lib.rs."""
    n = len(bounds)
    lines = [
        "// Paste into crates/orpheus-input/src/lib.rs (as LADDER2 under #[cfg(feature = \"cappsu\")]):",
        f"const LADDER6: [(u16, Key); {n}] = [",
    ]
    for hi, rust_key, label, med in bounds:
        lines.append(f"    ({hi}, {rust_key}), // {label} (median {med})")
    lines.append("];")
    return "\n".join(lines)


def sample_idle(dev: Any, count: int = 20, interval_s: float = 0.02) -> tuple[int, list[int]]:
    """Sample idle LRADC6_DATA while no button is pressed."""
    samples: list[int] = []
    for _ in range(count):
        samples.append(read_lradc6(dev))
        time.sleep(interval_s)
    return median_int(samples), samples


def capture_button(
    dev: Any,
    idle: int,
    hold_samples: int = 3,
    poll_s: float = 0.01,
    max_spread: int = 25,
) -> tuple[int | None, list[int]]:
    """Wait for press (LRADC6 < idle - 100 or ONOFF_CTL bit 1), collect samples, wait for release."""
    press_thresh = idle - 100
    release_thresh = idle - 60

    print(" waiting for press...", end="", flush=True)
    while True:
        v = read_lradc6(dev)
        if v < press_thresh:
            first_v = v
            break
        if read_power(dev):
            print(" ONOFF/Power (ONOFF_CTL bit 1)!", end="", flush=True)
            while read_power(dev):
                time.sleep(poll_s)
            print(" released.")
            return None, []
        time.sleep(poll_s)

    # Short settle window so quick taps still capture cleanly.
    time.sleep(0.015)

    collected: list[int] = []
    while len(collected) < hold_samples:
        v = read_lradc6(dev)
        if v >= release_thresh:
            if not collected:
                collected.append(first_v)
            break
        collected.append(v)
        if len(collected) >= hold_samples:
            window = collected[-hold_samples:]
            if max(window) - min(window) > max_spread:
                collected = window[1:]
        time.sleep(poll_s)

    med = median_int(collected)
    print(f" median={med} (n={len(collected)}, {min(collected)}..{max(collected)})", end="", flush=True)
    while read_lradc6(dev) <= release_thresh:
        time.sleep(poll_s)
    print(" -> released.")
    return med, collected


def prompt_custom_button(default_label: str, default_key: str) -> tuple[str, str]:
    """Prompt the user for a custom button label and Rust Key variant."""
    label = input(f"  Custom button label [{default_label}]: ").strip() or default_label
    print(f"  Rust Key choices: {', '.join(VALID_RUST_KEYS)}")
    rust_key = input(f"  Rust Key variant [{default_key}]: ").strip() or default_key
    if not rust_key.startswith("Key::"):
        rust_key = f"Key::{rust_key}"
    return label, rust_key


def run_interactive(
    output_path: str,
    idle_samples: int,
    hold_samples: int,
    prompt_each: bool = False,
) -> int:
    """Run the Cappsu LRADC6 capture session (auto-advances by default)."""
    dev = connect_device()
    info = read_info(dev)
    if info:
        print(
            f"Connected to Orpheus {DEV_VID:04x}:{DEV_PID:04x} "
            f"(proto v{info['version']}, uptime {info['uptime_ms']} ms, "
            f"batt {info['battery_mv']} mV, build '{info['build_id']}')"
        )
    else:
        print(f"Connected to Orpheus {DEV_VID:04x}:{DEV_PID:04x}")

    print(f"\nKeep all buttons released. Sampling idle LRADC6 (0x{LRADC6_DATA_ADDR:08X})...")
    idle, idle_raw = sample_idle(dev, count=idle_samples)
    print(f"Idle LRADC6 median: {idle} (min={min(idle_raw)}, max={max(idle_raw)}; expected ~838)")
    if idle < 700:
        print("WARNING: Idle value is unusually low (< 700). Is a button stuck or LRADC6 unconfigured?")

    print(f"Stock KEY.DRV nominal values: {STOCK_THRESHOLDS}")
    if prompt_each:
        print("\nFor each button: press Enter to capture, 's' to skip, 'r' to rename/change key, 'q' to finish.\n")
    else:
        print("\nJust tap each button as prompted (no Enter needed; Ctrl-C to finish early).\n")

    captured: list[dict[str, Any]] = []
    seen_stock_indices: dict[int, str] = {}

    def record_capture(label: str, rust_key: str) -> None:
        med, samples = capture_button(dev, idle=idle, hold_samples=hold_samples)
        if med is None:
            print(f"  Recorded '{label}' as PMU ONOFF/Power (not on LRADC6).\n")
            captured.append(
                {
                    "label": label,
                    "rust_key": "Key::Power",
                    "source": "onoff_ctl",
                    "median": None,
                }
            )
            return
        idx, nearest, delta = match_stock_threshold(med)
        status = "OK" if abs(delta) <= STOCK_WARN_DELTA else "WARN (>25 counts off)"
        print(f"  Stock KEY.DRV match: slot #{idx} (nominal {nearest}, delta {delta:+d}) [{status}]")
        if idx in seen_stock_indices:
            print(f"  WARNING: slot #{idx} was already matched by '{seen_stock_indices[idx]}'!")
        else:
            seen_stock_indices[idx] = label
        captured.append(
            {
                "label": label,
                "rust_key": rust_key,
                "median": med,
                "samples": samples,
                "stock_index": idx,
                "nearest_stock": nearest,
                "stock_delta": delta,
            }
        )
        print()

    def handle_one(idx_num: int, total: int, label: str, rust_key: str) -> bool:
        if not prompt_each:
            print(f"[{idx_num}/{total}] Press [{label}] ({rust_key}):", end="", flush=True)
            record_capture(label, rust_key)
            return True
        while True:
            choice = input(f"Button [{label}] ({rust_key}) — [Enter=capture / s=skip / r=rename / q=finish]: ").strip().lower()
            if choice == "q":
                return False
            if choice == "s":
                print(f"  Skipped {label}.\n")
                return True
            if choice == "r":
                label, rust_key = prompt_custom_button(label, rust_key)
                continue
            if choice == "":
                record_capture(label, rust_key)
                return True
            print("  Invalid choice; enter '', 's', 'r', or 'q'.")

    try:
        total = len(DEFAULT_BUTTONS)
        for idx_num, (label, rust_key) in enumerate(DEFAULT_BUTTONS, start=1):
            if not handle_one(idx_num, total, label, rust_key):
                break

        if prompt_each:
            while True:
                more = input("Capture an additional custom button? [y/N]: ").strip().lower()
                if more != "y":
                    break
                label, rust_key = prompt_custom_button("Custom", "Key::Menu")
                if not handle_one(len(captured) + 1, len(captured) + 1, label, rust_key):
                    break
    except KeyboardInterrupt:
        print("\nStopped early; saving captured buttons...")

    lradc_captured = [e for e in captured if e.get("median") is not None]
    if not lradc_captured:
        print("No LRADC6 buttons captured; nothing written.")
        return 1

    bounds = compute_upper_bounds(lradc_captured, idle=idle)
    rust_snippet = format_rust_ladder(bounds)

    payload = {
        "captured_at": dt.datetime.now(dt.timezone.utc).isoformat(),
        "vid": f"0x{DEV_VID:04x}",
        "pid": f"0x{DEV_PID:04x}",
        "lradc6_addr": f"0x{LRADC6_DATA_ADDR:08X}",
        "idle": idle,
        "idle_samples": idle_raw,
        "stock_thresholds": STOCK_THRESHOLDS,
        "buttons": captured,
        "computed_upper_bounds": [
            {"upper_bound": hi, "rust_key": rk, "label": lbl, "median": med}
            for hi, rk, lbl, med in bounds
        ],
    }

    with open(output_path, "w", encoding="utf-8") as fh:
        json.dump(payload, fh, indent=2)
        fh.write("\n")

    print(f"\nSaved capture to {output_path}\n")
    print(rust_snippet)
    return 0


def run_self_test() -> int:
    """Offline self-test for stock threshold matching, midpoints, and Rust output."""
    assert median_int([53, 54, 55, 54, 54]) == 54
    assert match_stock_threshold(54) == (0, 54, 0)
    assert match_stock_threshold(139) == (1, 134, +5)
    assert match_stock_threshold(428) == (4, 434, -6)
    assert match_stock_threshold(550) == (5, 550, 0)

    sample_entries = [
        {"label": "Play/OK", "rust_key": "Key::Ok", "median": 434},
        {"label": "Back/Menu", "rust_key": "Key::Menu", "median": 54},
        {"label": "Back", "rust_key": "Key::Back", "median": 134},
        {"label": "Prev", "rust_key": "Key::Prev", "median": 242},
        {"label": "Next", "rust_key": "Key::Next", "median": 347},
        {"label": "Up/Vol+", "rust_key": "Key::VolUp", "median": 550},
    ]
    bounds = compute_upper_bounds(sample_entries, idle=838)
    assert [b[0] for b in bounds] == [94, 188, 294, 390, 492, 650], bounds
    rust = format_rust_ladder(bounds)
    assert "const LADDER6: [(u16, Key); 6] = [" in rust
    assert "(94, Key::Menu)," in rust
    assert "(650, Key::VolUp)," in rust
    print("self-test passed:")
    print(rust)
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        description="Interactive Cappsu LRADC6 button mapper over Orpheus USB devchan (1209:0001)."
    )
    parser.add_argument(
        "--output",
        default="/tmp/cappsu-keys.json",
        help="Path to write captured JSON (default: /tmp/cappsu-keys.json)",
    )
    parser.add_argument(
        "--idle-samples",
        type=int,
        default=20,
        help="Number of idle samples to average (default: 20)",
    )
    parser.add_argument(
        "--hold-samples",
        type=int,
        default=3,
        help="Number of stable held samples per button (default: 3)",
    )
    parser.add_argument(
        "--prompt",
        action="store_true",
        help="Prompt for Enter/skip/rename before each button instead of auto-advancing.",
    )
    parser.add_argument(
        "--self-test",
        action="store_true",
        help="Run offline threshold-matching and Rust-formatting self-test without USB hardware.",
    )
    args = parser.parse_args(argv)

    if args.self_test:
        return run_self_test()
    return run_interactive(args.output, args.idle_samples, args.hold_samples, prompt_each=args.prompt)

if __name__ == "__main__":
    sys.exit(main())
