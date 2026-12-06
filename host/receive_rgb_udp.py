#!/usr/bin/env python3
"""Receive ZRGB UDP frames from video_udp_packetizer.v and save as PNG images."""

from __future__ import annotations

import argparse
import socket
import struct
import time
from dataclasses import dataclass, field
from pathlib import Path

from PIL import Image


MAGIC = b"ZRGB"
HEADER = struct.Struct("!4sIHHHH")
CHUNK_SIZE = 1440


@dataclass
class Frame:
    width: int
    height: int
    first_seen: float = field(default_factory=time.monotonic)
    chunks: dict[int, bytes] = field(default_factory=dict)

    @property
    def total_bytes(self) -> int:
        return self.width * self.height * 3

    @property
    def packet_count(self) -> int:
        return (self.total_bytes + CHUNK_SIZE - 1) // CHUNK_SIZE


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Receive scaled RGB888 frames from FPGA over UDP.")
    parser.add_argument("--board-ip", default="192.168.1.10")
    parser.add_argument("--bind-ip", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=1234)
    parser.add_argument("--width", type=int, default=None, help="Optional target zoom width (32..1920)")
    parser.add_argument("--height", type=int, default=None, help="Optional target zoom height (24..1080)")
    parser.add_argument("--output-dir", type=Path, default=Path("received_rgb"))
    parser.add_argument("--no-start-command", action="store_true")
    return parser.parse_args()


def save_if_complete(output_dir: Path, frame_id: int, frame: Frame) -> bool:
    if len(frame.chunks) != frame.packet_count:
        return False
    try:
        rgb_bytes = b"".join(frame.chunks[i] for i in range(frame.packet_count))
    except KeyError:
        return False
    if len(rgb_bytes) != frame.total_bytes:
        return False

    output_dir.mkdir(parents=True, exist_ok=True)
    dest = output_dir / f"frame_{frame_id:08d}_{frame.width}x{frame.height}.png"
    Image.frombytes("RGB", (frame.width, frame.height), rgb_bytes).save(dest)
    print(f"saved {dest} ({frame.width}x{frame.height}, {frame.packet_count} UDP packets)")
    return True


def main() -> None:
    args = parse_args()
    frames: dict[int, Frame] = {}
    board = (args.board_ip, args.port)

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as udp_socket:
        udp_socket.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 * 1024 * 1024)
        udp_socket.bind((args.bind_ip, args.port))
        udp_socket.settimeout(1.0)

        if args.width is not None and args.height is not None:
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
                if magic != MAGIC or width == 0 or height == 0:
                    print(f"ignored non-ZRGB packet from {source[0]}:{source[1]}")
                    continue
                chunk = payload[HEADER.size : HEADER.size + chunk_length]
                if len(chunk) != chunk_length:
                    continue

                frame = frames.get(frame_id)
                if frame is None or frame.width != width or frame.height != height:
                    frame = Frame(width, height)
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
