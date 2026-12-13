#!/usr/bin/env python3
"""Bit-exact host verifier for ZRGB/Z565 UDP packets, 'AF' command encoding, and HDMI output."""

from __future__ import annotations

import math
import queue
import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "host"))

from ov5640_zoom_viewer import UdpRgbZoomReceiver  # noqa: E402
from receive_rgb_udp import (  # noqa: E402
    AF_CMD,
    build_affine_command,
    decode_rgb565_to_rgb888,
)


def make_source_rgb888(src_w: int = 64, src_h: int = 48) -> list[list[tuple[int, int, int]]]:
    grid: list[list[tuple[int, int, int]]] = []
    for y in range(src_h):
        row: list[tuple[int, int, int]] = []
        for x in range(src_w):
            r5 = ((x * 31) // (src_w - 1)) & 0x1F
            g6 = ((y * 63) // (src_h - 1)) & 0x3F
            b5 = (((x + y) * 31) // (src_w + src_h - 2)) & 0x1F
            row.append(((r5 << 3) | (r5 >> 2), (g6 << 2) | (g6 >> 4), (b5 << 3) | (b5 >> 2)))
        grid.append(row)
    return grid


def ref_warp_frame(
    src_grid: list[list[tuple[int, int, int]]],
    out_w: int,
    out_h: int,
    a_q: int,
    b_q: int,
    c_q: int,
    d_q: int,
    cx_q4: int = 504,
    cy_q4: int = 376,
    as_rgb565: bool = False,
) -> bytes:
    """Bit-exact Python model of warp_engine.v fixed-point affine + bilinear pipeline."""
    src_h = len(src_grid)
    src_w = len(src_grid[0])

    prod_ax = (out_w - 1) * a_q
    prod_by = (out_h - 1) * b_q
    prod_cx = (out_w - 1) * c_q
    prod_dy = (out_h - 1) * d_q

    row_sx0 = (cx_q4 << 8) - (prod_ax >> 1) - (prod_by >> 1)
    row_sy0 = (cy_q4 << 8) - (prod_cx >> 1) - (prod_dy >> 1)

    out = bytearray()
    for oy in range(out_h):
        sx = row_sx0 + oy * b_q
        sy = row_sy0 + oy * d_q
        for _ox in range(out_w):
            x0 = sx >> 12
            y0 = sy >> 12
            if 0 <= x0 < src_w and 0 <= y0 < src_h:
                x1 = x0 if x0 == src_w - 1 else x0 + 1
                y1 = y0 if y0 == src_h - 1 else y0 + 1
                wx = (sx >> 4) & 0xFF
                wy = (sy >> 4) & 0xFF
                p00 = src_grid[y0][x0]
                p10 = src_grid[y0][x1]
                p01 = src_grid[y1][x0]
                p11 = src_grid[y1][x1]
                rgb = []
                for ch in range(3):
                    top = (p00[ch] << 8) + wx * (p10[ch] - p00[ch])
                    bot = (p01[ch] << 8) + wx * (p11[ch] - p01[ch])
                    val = ((top << 8) + wy * (bot - top) + 32768) >> 16
                    rgb.append(max(0, min(255, val)))
                r8, g8, b8 = rgb
            else:
                r8, g8, b8 = 0, 0, 0

            if as_rgb565:
                r5 = r8 >> 3
                g6 = g8 >> 2
                b5 = b8 >> 3
                r8 = (r5 << 3) | (r5 >> 2)
                g8 = (g6 << 2) | (g6 >> 4)
                b8 = (b5 << 3) | (b5 >> 2)
            out.extend((r8, g8, b8))
            sx += a_q
            sy += c_q
    return bytes(out)


def check_command_and_rgb565_helpers() -> None:
    # Verify build_affine_command packing & signed fields
    cmd = build_affine_command(
        target_mask=0x03,
        fmt_rgb565=True,
        width=800,
        height=600,
        angle_deg=90.0,
        zoom=1.5,
        rot_enabled=True,
        zoom_enabled=True,
        src_w=640,
        src_h=480,
    )
    assert len(cmd) == 28, len(cmd)
    magic, mask, flags, w, h, a_q, b_q, c_q, d_q, cx, cy = AF_CMD.unpack(cmd)
    assert magic == b"AF"
    assert mask == 3 and flags == 1 and w == 800 and h == 600
    assert a_q == 0 and b_q == 2731 and c_q == -2731 and d_q == 0
    assert cx == 5112 and cy == 3832

    # Verify rot_enabled=False overrides angle to 0 deg
    cmd_norot = build_affine_command(1, False, 640, 480, angle_deg=45.0, zoom=2.0, rot_enabled=False)
    _, _, flags2, _, _, a2, b2, c2, d2, _, _ = AF_CMD.unpack(cmd_norot)
    assert flags2 == 0 and a2 == 2048 and b2 == 0 and c2 == 0 and d2 == 2048

    # Verify decode_rgb565_to_rgb888 bit replication
    sample = struct.pack(">HH", 0xF800, 0x07E0)  # pure red, pure green
    assert decode_rgb565_to_rgb888(sample) == bytes((255, 0, 0, 0, 255, 0))


def check_sim_outputs(packets_path: Path, hdmi_path: Path) -> None:
    check_command_and_rgb565_helpers()
    src_grid = make_source_rgb888(64, 48)

    # Expected 5 UDP frames matching tb_ov5640_zoom_pipeline.v scenarios
    sz1_ax = ((64 - 1) << 12) // (96 - 1)
    sz1_dy = ((48 - 1) << 12) // (72 - 1)
    expected_udp = [
        ("ZRGB", 96, 72, sz1_ax, 0, 0, sz1_dy, False),
        ("Z565", 64, 48, 3271, 2465, -2465, 3271, True),
        ("ZRGB", 48, 36, 3862, 3862, -3862, 3862, False),
        ("Z565", 80, 60, 0, 2731, -2731, 0, True),
        ("ZRGB", 64, 48, 4096, 0, 0, 4096, False),
    ]

    receiver = UdpRgbZoomReceiver("127.0.0.1", 1234, "127.0.0.1")
    receiver.output = queue.Queue()
    for line in packets_path.read_text(encoding="ascii").splitlines():
        raw_hex = line.strip()
        if raw_hex:
            receiver._accept(bytes.fromhex(raw_hex), ("192.168.1.10", 1234))

    assert receiver.stats.invalid_packets == 0, receiver.stats.last_invalid
    assert receiver.stats.dropped_frames == 0, receiver.stats.dropped_frames
    assert receiver.stats.frames == len(expected_udp), f"got {receiver.stats.frames} frames"

    for idx, (exp_magic, w, h, a_q, b_q, c_q, d_q, is_565) in enumerate(expected_udp, start=1):
        frame_id, got_w, got_h, rgb_bytes, _src, got_magic = receiver.output.get_nowait()
        if got_magic == "Z565":
            rgb_bytes = decode_rgb565_to_rgb888(rgb_bytes)
        assert got_magic == exp_magic, f"frame {idx}: got {got_magic}, exp {exp_magic}"
        assert (got_w, got_h) == (w, h), f"frame {idx}: got {(got_w, got_h)}, exp {(w, h)}"
        exp_rgb = ref_warp_frame(src_grid, w, h, a_q, b_q, c_q, d_q, as_rgb565=is_565)
        if rgb_bytes != exp_rgb:
            for p_i in range(0, len(exp_rgb), 3):
                if rgb_bytes[p_i : p_i + 3] != exp_rgb[p_i : p_i + 3]:
                    px = p_i // 3
                    raise AssertionError(
                        f"UDP frame #{frame_id} ({exp_magic} {w}x{h}) mismatch at ({px % w}, {px // w}): "
                        f"got {tuple(rgb_bytes[p_i:p_i+3])} != exp {tuple(exp_rgb[p_i:p_i+3])}"
                    )

    # Verify independent HDMI_B frame from Scenario 5: 64x48, 30 deg, 1.2x (a=2956, b=1707)
    hdmi_lines = [ln.strip() for ln in hdmi_path.read_text(encoding="ascii").splitlines() if ln.strip()]
    assert len(hdmi_lines) == 64 * 48, f"got {len(hdmi_lines)} HDMI pixels"
    got_hdmi_rgb = bytes.fromhex("".join(hdmi_lines))
    exp_hdmi_rgb = ref_warp_frame(src_grid, 64, 48, 2956, 1707, -1707, 2956, as_rgb565=True)
    if got_hdmi_rgb != exp_hdmi_rgb:
        for p_i in range(0, len(exp_hdmi_rgb), 3):
            if got_hdmi_rgb[p_i : p_i + 3] != exp_hdmi_rgb[p_i : p_i + 3]:
                px = p_i // 3
                raise AssertionError(
                    f"HDMI frame mismatch at ({px % 64}, {px // 64}): "
                    f"got {tuple(got_hdmi_rgb[p_i:p_i+3])} != exp {tuple(exp_hdmi_rgb[p_i:p_i+3])}"
                )

    print(
        f"Host & pixel check PASS: {len(expected_udp)} UDP frames (ZRGB+Z565) and "
        f"HDMI_B 64x48 (30deg 1.2x) match fixed-point reference bit-for-bit "
        f"({receiver.stats.packets} UDP packets)"
    )


if __name__ == "__main__":
    packets_file = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("packets.hex")
    hdmi_file = Path(sys.argv[2]) if len(sys.argv) > 2 else Path("hdmi_frame.hex")
    check_sim_outputs(packets_file, hdmi_file)
