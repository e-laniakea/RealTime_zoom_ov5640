#!/usr/bin/env python3
"""Headless-safe Tk GUI loopback integration check for ZRGB, Z565, and AF commands."""

from __future__ import annotations

import argparse
import math
import socket
import struct
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "host"))

from ov5640_zoom_viewer import CHUNK_SIZE, HEADER, ZoomViewer  # noqa: E402
from receive_rgb_udp import AF_CMD, MAGIC_565, MAGIC_888  # noqa: E402


def _send_rgb_packets(
    sock: socket.socket,
    addr: tuple[str, int],
    frame_id: int,
    width: int,
    height: int,
    payload: bytes,
    magic: bytes,
    bpp: int,
) -> None:
    pkt_id = 0
    for offset in range(0, len(payload), CHUNK_SIZE):
        chunk = payload[offset : offset + CHUNK_SIZE]
        pkt = HEADER.pack(magic, frame_id, width, height, pkt_id, len(chunk)) + chunk
        sock.sendto(pkt, addr)
        pkt_id += 1
    assert len(payload) == width * height * bpp


def main() -> None:
    viewer = ZoomViewer(argparse.Namespace(board_ip="127.0.0.1", bind_ip="127.0.0.1", port=0))
    viewer.withdraw()
    viewer.update()

    deadline = time.monotonic() + 2.0
    while viewer.receiver._socket is None and time.monotonic() < deadline:
        viewer.update()
        time.sleep(0.01)

    sock = viewer.receiver._socket
    assert sock is not None, "Receiver socket failed to bind"
    listen_port = sock.getsockname()[1]

    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as peer:
        peer.bind(("127.0.0.1", 0))
        peer.settimeout(2.0)
        viewer.receiver.port = peer.getsockname()[1]
        target = ("127.0.0.1", listen_port)

        # Frame 1: ZRGB (RGB888)
        w1, h1 = 64, 48
        buf888 = bytearray()
        for y in range(h1):
            for x in range(w1):
                buf888.extend(((x * 4) & 255, (y * 5) & 255, 128))
        _send_rgb_packets(peer, target, 1, w1, h1, bytes(buf888), MAGIC_888, 3)

        # Frame 2: Z565 (RGB565 big-endian)
        w2, h2 = 48, 36
        buf565 = bytearray()
        for y in range(h2):
            for x in range(w2):
                px = ((x & 31) << 11) | ((y & 63) << 5) | ((x + y) & 31)
                buf565.extend(struct.pack(">H", px))
        _send_rgb_packets(peer, target, 2, w2, h2, bytes(buf565), MAGIC_565, 2)

        deadline = time.monotonic() + 3.0
        while (
            viewer.receiver.stats.frames < 2
            or viewer.last_image is None
            or viewer.last_image.size != (w2, h2)
        ) and time.monotonic() < deadline:
            viewer.update()
            time.sleep(0.01)

        assert viewer.receiver.stats.frames == 2, viewer.receiver.stats
        assert viewer.last_image is not None and viewer.last_image.size == (w2, h2)
        assert viewer.receiver.stats.last_magic == "Z565"

        # Verify AF affine command from viewer
        viewer.receiver.set_affine(0x03, True, 800, 600, angle_deg=37.0, zoom=1.25)
        cmd, _ = peer.recvfrom(64)
        assert len(cmd) == 28
        magic, mask, flags, cw, ch, a_q, b_q, _c_q, _d_q, _cx, _cy = AF_CMD.unpack(cmd)
        assert magic == b"AF" and mask == 3 and flags == 1 and (cw, ch) == (800, 600)
        assert a_q == int(round((math.cos(math.radians(37.0)) / 1.25) * 4096.0))
        assert b_q == int(round((math.sin(math.radians(37.0)) / 1.25) * 4096.0))

        # Verify viewer close sends '0' stop command
        viewer.close()
        stop_cmd, _ = peer.recvfrom(64)
        assert stop_cmd == b"0", stop_cmd

    print("GUI loopback check PASS (ZRGB + Z565 + AF command)")


if __name__ == "__main__":
    main()
