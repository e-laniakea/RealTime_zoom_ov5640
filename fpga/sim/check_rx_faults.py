"""Exercise receiver counters offline, without Tk windows, sockets or sleeps."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "host"))
from ov5640_zoom_viewer import CHUNK_SIZE, FRAME_TIMEOUT, HEADER, UdpRgbZoomReceiver


def check(magic, bpp):
    peer = ("127.0.0.1", 1234)
    rx = UdpRgbZoomReceiver("127.0.0.1", 0, peer[0])
    stats = rx.stats
    w = h = 49  # short last packet in both formats
    raw = bytes(i % 251 for i in range(w * h * bpp))
    blocks = [raw[i:i + CHUNK_SIZE] for i in range(0, len(raw), CHUNK_SIZE)]
    n = len(blocks)
    buffer = memoryview(bytearray(HEADER.size + CHUNK_SIZE))

    def feed(fid, ids=range(n)):
        for pid in ids:
            data = blocks[pid]
            size = HEADER.size + len(data)
            HEADER.pack_into(buffer, 0, magic, fid, w, h, pid, len(data))
            buffer[HEADER.size:size] = data
            rx._accept(buffer[:size], peer)

    def expect(fid):
        assert rx.output.get_nowait() == (fid, w, h, raw, peer, magic.decode())

    # Reverse order, duplicate before completion, then another after completion.
    feed(1, reversed(range(1, n)))
    feed(1, [1])
    assert stats.frames == 0 and stats.duplicates == 1
    feed(1, [0, 0])
    expect(1)
    assert stats.frames == 1 and stats.duplicates == 2 and not rx.frames

    # Frame 3 must arrive even while frame 2 is missing its middle and tail.
    feed(2, [i for i in range(n) if i not in (1, n - 1)])
    feed(3)
    expect(3)
    rx._expire_frames()
    assert stats.dropped_frames == 0 and stats.missing_packets == 0
    rx.frames[2].first_seen -= FRAME_TIMEOUT + 1
    rx._expire_frames()
    rx._expire_frames()  # a second scan must not count the same loss twice
    assert not rx.frames and stats.timeouts == stats.dropped_frames == 1
    assert stats.missing_packets == 2 and stats.overwritten == 0

    # Stall display, verify only the two oldest complete frames are evicted.
    depth = rx.output.maxsize
    assert depth > 0
    for fid in range(4, 6 + depth):
        feed(fid)
    assert stats.overwritten == 2 and rx.output.qsize() == depth
    for fid in range(6, 6 + depth):
        expect(fid)
    feed(6 + depth)
    expect(6 + depth)
    assert rx.output.empty() and not rx.frames and stats.frames == depth + 5
    assert stats.packets == (depth + 6) * n  # two duplicates, two omissions
    assert (stats.duplicates, stats.timeouts, stats.missing_packets, stats.dropped_frames,
            stats.overwritten, stats.invalid_packets, stats.conflicts, stats.bad_lengths) == (
                2, 1, 2, 1, 2, 0, 0, 0), stats
    print(f"{magic.decode()} PASS: {stats.frames} complete, 2 duplicates, "
          "1 timeout / 2 missing packets, 2 display evictions, recovery OK")


if __name__ == "__main__":
    check(b"Z565", 2)
    check(b"ZRGB", 3)
