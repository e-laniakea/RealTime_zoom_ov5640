#!/usr/bin/env python3
"""Receive ZRGB (RGB888) and Z565 (RGB565) UDP frames from the FPGA and save as PNG."""

from __future__ import annotations

import argparse
from array import array
import math
import socket
import struct
import time
from dataclasses import dataclass, field
from pathlib import Path

from PIL import Image


MAGIC_888 = b"ZRGB"
MAGIC_565 = b"Z565"
HEADER = struct.Struct("!4sIHHHH")
AF_CMD = struct.Struct("!2sBBHHiiiiHH")
CHUNK_SIZE = 1440


# Pillow's raw decoder scales the channels to 255. Recover their top
# 5/6 bits, then replicate the high bits exactly as the FPGA does.
_EXPAND_5 = [(v & 0xF8) | (v >> 5) for v in range(256)]
_EXPAND_6 = [(v & 0xFC) | (v >> 6) for v in range(256)]
_EXPAND_565 = _EXPAND_5 + _EXPAND_6 + _EXPAND_5


def rgb565_image(payload: bytes, size: tuple[int, int]) -> Image.Image:
    if len(payload) != size[0] * size[1] * 2:
        raise ValueError("Invalid RGB565 frame length")
    # BGR;16 expects the low byte first. The Z565 wire format is big-endian.
    words = array("H", payload)
    words.byteswap()
    return Image.frombytes("RGB", size, words.tobytes(), "raw", "BGR;16").point(_EXPAND_565)


def decode_rgb565_to_rgb888(payload: bytes) -> bytes:
    """Convert big-endian RGB565 bytes into packed RGB888 bytes."""
    return rgb565_image(payload, (len(payload) // 2, 1)).tobytes() if payload else b""


def build_affine_command(
    target_mask: int,
    fmt_rgb565: bool,
    width: int,
    height: int,
    angle_deg: float = 0.0,
    zoom: float = 1.0,
    rot_enabled: bool = True,
    zoom_enabled: bool = True,
    src_w: int = 1280,
    src_h: int = 720,
) -> bytes:
    """Build a 28-byte 'AF' affine + pixel-format UDP control packet."""
    eff_angle = angle_deg if rot_enabled else 0.0
    eff_zoom = max(0.1, zoom if zoom_enabled else 1.0)
    rad = math.radians(eff_angle)
    inv_z = 4096.0 / eff_zoom
    a_q = int(round(math.cos(rad) * inv_z))
    b_q = int(round(math.sin(rad) * inv_z))
    c_q = int(round(-math.sin(rad) * inv_z))
    d_q = int(round(math.cos(rad) * inv_z))
    cx_q4 = int(round(((src_w - 1) / 2.0) * 16.0))
    cy_q4 = int(round(((src_h - 1) / 2.0) * 16.0))
    flags = 0x01 if fmt_rgb565 else 0x00
    return AF_CMD.pack(
        b"AF",
        target_mask & 0x03,
        flags,
        max(32, min(1920, int(width))),
        max(24, min(1080, int(height))),
        a_q,
        b_q,
        c_q,
        d_q,
        cx_q4,
        cy_q4,
    )


@dataclass
class Frame:
    width: int
    height: int
    magic: bytes = MAGIC_888
    first_seen: float = field(default_factory=time.monotonic)
    chunks: dict[int, bytes] = field(default_factory=dict)

    @property
    def bytes_per_pixel(self) -> int:
        return 2 if self.magic == MAGIC_565 else 3

    @property
    def total_bytes(self) -> int:
        return self.width * self.height * self.bytes_per_pixel

    @property
    def packet_count(self) -> int:
        return (self.total_bytes + CHUNK_SIZE - 1) // CHUNK_SIZE


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Receive ZRGB/Z565 frames from FPGA over UDP.")
    parser.add_argument("--board-ip", default="192.168.1.10")
    parser.add_argument("--bind-ip", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=1234)
    parser.add_argument("--width", type=int, default=None, help="Output width (32..1920)")
    parser.add_argument("--height", type=int, default=None, help="Output height (24..1080)")
    parser.add_argument("--angle", type=float, default=None, help="Rotation angle in degrees")
    parser.add_argument("--zoom", type=float, default=None, help="Stepless zoom ratio (e.g. 0.25..4.0)")
    parser.add_argument("--format", choices=("rgb888", "rgb565"), default=None, help="UDP pixel format")
    parser.add_argument("--target", choices=("both", "pc", "hdmi"), default="both", help="Target channel")
    parser.add_argument("--output-dir", type=Path, default=Path("received_rgb"))
    parser.add_argument("--no-start-command", action="store_true")
    return parser.parse_args()


def save_if_complete(output_dir: Path, frame_id: int, frame: Frame) -> bool:
    if len(frame.chunks) != frame.packet_count:
        return False
    try:
        raw_bytes = b"".join(frame.chunks[i] for i in range(frame.packet_count))
    except KeyError:
        return False
    if len(raw_bytes) != frame.total_bytes:
        return False

    rgb_bytes = decode_rgb565_to_rgb888(raw_bytes) if frame.magic == MAGIC_565 else raw_bytes
    fmt_tag = "rgb565" if frame.magic == MAGIC_565 else "rgb888"
    output_dir.mkdir(parents=True, exist_ok=True)
    dest = output_dir / f"frame_{frame_id:08d}_{frame.width}x{frame.height}_{fmt_tag}.png"
    Image.frombytes("RGB", (frame.width, frame.height), rgb_bytes).save(dest)
    print(f"saved {dest} ({frame.width}x{frame.height}, {fmt_tag}, {frame.packet_count} UDP packets)")
    return True


def main() -> None:
    args = parse_args()
    frames: dict[int, Frame] = {}
    board = (args.board_ip, args.port)
    target_map = {"pc": 0x01, "hdmi": 0x02, "both": 0x03}

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp_socket:
        if hasattr(socket, "SIO_UDP_CONNRESET"):
            udp_socket.ioctl(socket.SIO_UDP_CONNRESET, False)
        udp_socket.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 * 1024 * 1024)
        udp_socket.bind((args.bind_ip, args.port))
        udp_socket.settimeout(1.0)

        use_af = any(v is not None for v in (args.angle, args.zoom, args.format)) or args.target != "both"
        if use_af:
            w = args.width if args.width is not None else 1280
            h = args.height if args.height is not None else 720
            angle = args.angle if args.angle is not None else 0.0
            zoom = args.zoom if args.zoom is not None else 1.0
            fmt_565 = args.format == "rgb565"
            cmd = build_affine_command(target_map[args.target], fmt_565, w, h, angle, zoom)
            udp_socket.sendto(cmd, board)
            print(
                f"sent AF target={args.target} {w}x{h} angle={angle:.1f}deg "
                f"zoom={zoom:.2f}x fmt={'Z565' if fmt_565 else 'ZRGB'} to {board[0]}:{board[1]}"
            )
        elif args.width is not None and args.height is not None:
            cmd = b"SZ" + struct.pack("!HH", args.width, args.height)
            udp_socket.sendto(cmd, board)
            print(f"sent zoom resolution {args.width}x{args.height} to {board[0]}:{board[1]}")

        if not args.no_start_command:
            udp_socket.sendto(b"1", board)
            print(f"sent start command to {board[0]}:{board[1]}")

        print(f"listening on {args.bind_ip}:{args.port}; press Ctrl+C to stop")
        try:
            while True:
                try:
                    payload, source = udp_socket.recvfrom(4096)
                except socket.timeout:
                    now = time.monotonic()
                    stale = [fid for fid, f in frames.items() if now - f.first_seen > 3.0]
                    for fid in stale:
                        print(f"drop frame {fid}: packet timeout")
                        del frames[fid]
                    continue

                if len(payload) < HEADER.size:
                    continue
                magic, frame_id, width, height, packet_id, chunk_length = HEADER.unpack_from(payload)
                if magic not in (MAGIC_888, MAGIC_565) or width == 0 or height == 0:
                    print(f"ignored unsupported packet {magic!r} from {source[0]}:{source[1]}")
                    continue
                chunk = payload[HEADER.size : HEADER.size + chunk_length]
                if len(chunk) != chunk_length:
                    continue

                frame = frames.get(frame_id)
                if frame is None or frame.width != width or frame.height != height or frame.magic != magic:
                    frame = Frame(width, height, magic)
                    frames[frame_id] = frame
                frame.chunks[packet_id] = chunk

                if save_if_complete(args.output_dir, frame_id, frame):
                    del frames[frame_id]
        except KeyboardInterrupt:
            print("stopping")
            if not args.no_start_command:
                udp_socket.sendto(b"0", board)


if __name__ == "__main__":
    main()
