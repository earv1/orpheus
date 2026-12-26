#!/usr/bin/env python3
"""Capture a screenshot from a Cappsu running Orpheus over USB devchan (1209:0001).

Sources:
  gram       Read back the actual physical LCD panel GRAM (128x128 viewport) via RAMRD (0x2E).
  gram-full  Read back the entire 160x128 Cappsu LCD panel GRAM (stitches raw 0..128 + right 32..160).
  fb         Read Orpheus's software SRAM framebuffer (128x128) directly via REQ_FRAME.

Usage:
  DYLD_LIBRARY_PATH=/opt/homebrew/lib uv run --with pyusb --with pillow \\
      python3 tools/cappsu_screenshot.py [--source gram|gram-full|fb] [-o /tmp/cappsu_screen.png]
"""

import argparse
import struct
import sys
import time
import usb.core
from PIL import Image

VID = 0x1209
PID = 0x0001
REQ_FRAME = 0x03
REQ_TEST = 0x06
FB_MAX = 160 * 128 * 2


def send_test_cmd(dev, cmd: bytes, timeout_s: float = 4.0) -> str:
    dev.ctrl_transfer(0x40, REQ_TEST, 0, 0, cmd, timeout=2000)
    deadline = time.monotonic() + timeout_s
    last = ""
    while time.monotonic() < deadline:
        reply = bytes(dev.ctrl_transfer(0xC0, REQ_TEST, 0, 0, 512, timeout=2000)).decode(
            "utf-8", errors="replace"
        )
        last = reply
        if "queued" not in reply:
            return reply
        time.sleep(0.05)
    raise TimeoutError(f"Timed out waiting for {cmd!r}; last reply: {last!r}")


def read_frame_bytes(dev) -> bytes:
    buf = bytearray()
    chunk = 1024
    while len(buf) < FB_MAX:
        off = len(buf)
        n = min(chunk, FB_MAX - off)
        data = bytes(
            dev.ctrl_transfer(0xC0, REQ_FRAME, off & 0xFFFF, (off >> 16) & 0xFFFF, n, timeout=2000)
        )
        if not data:
            break
        buf.extend(data)
        if len(data) < n:
            break
    if len(buf) not in (128 * 128 * 2, 160 * 128 * 2):
        raise RuntimeError(f"Unexpected REQ_FRAME size: {len(buf)} bytes")
    return bytes(buf)


def rgb565_to_image(raw: bytes, width: int = 128, height: int = 128) -> Image.Image:
    img = Image.new("RGB", (width, height))
    px = img.load()
    for y in range(height):
        row_off = y * width * 2
        for x in range(width):
            val = struct.unpack_from("<H", raw, row_off + x * 2)[0]
            r = ((val >> 11) & 0x1F) * 255 // 31
            g = ((val >> 5) & 0x3F) * 255 // 63
            b = (val & 0x1F) * 255 // 31
            px[x, y] = (r, g, b)
    return img


def main() -> int:
    ap = argparse.ArgumentParser(description="Capture a screenshot from Cappsu Orpheus over USB.")
    ap.add_argument(
        "--source",
        choices=("gram", "gram-full", "fb"),
        default="gram",
        help="Capture source: physical panel GRAM (gram / gram-full) or SRAM framebuffer (fb).",
    )
    ap.add_argument("-o", "--output", default="/tmp/cappsu_screen.png", help="Output PNG path.")
    args = ap.parse_args()

    dev = usb.core.find(idVendor=VID, idProduct=PID)
    if dev is None:
        print(f"ERROR: Orpheus USB device {VID:04x}:{PID:04x} not found.", file=sys.stderr)
        return 1

    if args.source == "fb":
        raw = read_frame_bytes(dev)
        w = len(raw) // (128 * 2)
        img = rgb565_to_image(raw, w, 128)
        info = f"fb ({w}x128)"
    elif args.source == "gram":
        reply = send_test_cmd(dev, b"ui gram-shot")
        if not reply.startswith("gram-shot ok"):
            print(f"ERROR: firmware returned {reply!r}", file=sys.stderr)
            return 1
        raw = read_frame_bytes(dev)
        w = len(raw) // (128 * 2)
        img = rgb565_to_image(raw, w, 128)
        info = reply
    else:  # gram-full (160x128)
        r1 = send_test_cmd(dev, b"ui gram-shot raw")
        if not r1.startswith("gram-shot ok"):
            print(f"ERROR: firmware returned {r1!r}", file=sys.stderr)
            return 1
        raw1 = read_frame_bytes(dev)
        w1 = len(raw1) // (128 * 2)
        if w1 == 160:
            img = rgb565_to_image(raw1, 160, 128)
            info = r1
        else:
            left = rgb565_to_image(raw1, 128, 128)
            r2 = send_test_cmd(dev, b"ui gram-shot right")
            if not r2.startswith("gram-shot ok"):
                print(f"ERROR: firmware returned {r2!r}", file=sys.stderr)
                return 1
            right = rgb565_to_image(read_frame_bytes(dev), 128, 128)
            img = Image.new("RGB", (160, 128))
            img.paste(left, (0, 0))
            img.paste(right.crop((96, 0, 128, 128)), (128, 0))
            info = f"{r1} + {r2}"

    img.save(args.output)
    raw_rgb = img.tobytes()
    nonzero = sum(1 for i in range(0, len(raw_rgb), 3) if raw_rgb[i] | raw_rgb[i + 1] | raw_rgb[i + 2])
    total = img.width * img.height
    print(f"Saved {args.output} ({img.width}x{img.height}, non-black={nonzero}/{total}) [{info}]")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
