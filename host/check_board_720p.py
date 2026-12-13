"""Check native 720p on a connected board. Close the viewer before running.

This uses the viewer's receiver, with no rendering or disk writes. It changes
only the PC channel and stops the stream on exit. The board's IDs are assigned
at transmission, so ID continuity alone cannot prove the sensor frame rate.
"""
from __future__ import annotations

import argparse
import queue
import time
from dataclasses import replace

from link_speed import fps_budget, link_profile, wired_link_mbps
from ov5640_zoom_viewer import UdpRgbZoomReceiver, udp_errors


def choose_link(bind_ip: str, override: int | None) -> int:
    speed = wired_link_mbps(bind_ip)
    if speed is None:
        print("Local wired link speed unknown.")
    elif speed == 0:
        print("Local wired adapter disconnected or bind address unavailable.")
    else:
        print(f"Local wired adapter on {bind_ip}: {speed} Mb/s.")
    if override is not None:
        print(f"Testing the selected {override} Mb/s profile.")
        return override
    profile = link_profile(speed)
    if profile is None:
        print("Assuming 1000 Mb/s. Specify --link-mbps 100 for a 100 Mb/s FPGA port.")
        return 1000
    print(f"Testing {profile} Mb/s. Use --link-mbps if the FPGA port has a different speed.")
    return profile


def measure(rx, fmt: str, seconds: float, link_mbps: int = 1000) -> bool:
    target = fps_budget(link_mbps, 1280, 720, fmt == "Z565")
    # Retain the gigabit 30 +/- 0.5 criterion. On the slower link allow
    # 3% for command, FIFO and frame-boundary delays around packet pacing.
    tolerance = 0.5 if link_mbps == 1000 else target * 0.03
    lo, hi = target - tolerance, target + tolerance
    print(f"Testing {fmt} at 1280x720, 1x, 0 degrees for {seconds:g} s, "
          f"{link_mbps} Mb/s target {target:.2f} fps (pass band {lo:.2f}..{hi:.2f})", flush=True)
    deadline = time.monotonic() + 12.0
    retry_at = 0.0
    warm = 0
    while warm < 4:
        now = time.monotonic()
        if now > deadline:
            raise RuntimeError(f"No stable {fmt} stream. Check the camera, bit, IP and Ethernet link. "
                               f"Packets={rx.stats.packets}, {rx.stats.last_drop or rx.stats.last_invalid}")
        if now >= retry_at:
            rx.set_affine(1, fmt == "Z565", 1280, 720, 0.0, 1.0)
            rx.send_command(b"1")
            retry_at = now + 1.0
        try:
            first, w, h, _, source, mode = rx.output.get(timeout=0.2)
        except queue.Empty:
            continue
        warm = warm + 1 if (source[0], w, h, mode) == (rx.board_ip, 1280, 720, fmt) else 0

    initial = replace(rx.stats)
    err0 = udp_errors()
    start = time.monotonic()
    seen = {first}
    furthest = 0
    while time.monotonic() - start < seconds:
        try:
            # Count complete frame intervals. A 100 Mb/s ZRGB frame
            # takes ~256 ms, already longer than a 250 ms timeout.
            fid, w, h, _, source, mode = rx.output.get(timeout=max(0.25, 1.5 / target))
        except queue.Empty:
            continue
        if (source[0], w, h, mode) != (rx.board_ip, 1280, 720, fmt):
            raise RuntimeError(f"Unexpected source/mode during measurement: {source} {w}x{h} {mode}")
        distance = (fid - first) & 0xFFFFFFFF
        if distance >= 0x80000000:
            raise RuntimeError("Board reset or late frame from before the test window")
        furthest = max(furthest, distance)
        seen.add(fid)
    elapsed = time.monotonic() - start
    fps = (len(seen) - 1) / elapsed
    gaps = furthest + 1 - len(seen)
    err1 = udp_errors()
    if err0 is not None and err1 is not None:
        print(f"System-wide Windows IPv4 UDP errors: {(err1 - err0) & 0xFFFFFFFF}")
    stats = replace(rx.stats)
    changes = {key: getattr(stats, key) - getattr(initial, key) for key in
               ("packets", "dropped_frames", "missing_packets", "invalid_packets", "duplicates", "overwritten")}
    # A partial frame preceding a later completed ID may not have reached
    # its timeout yet. Exclude the next in-flight frame at the window edge.
    pending_missing = sum(
        frame.packet_count - frame.received for fid, frame in rx.frames.copy().items()
        if 0 < ((fid - first) & 0xFFFFFFFF) < furthest and fid not in seen
    )
    ok = (lo <= fps <= hi and not gaps and not pending_missing and
          not any(changes[k] for k in ("dropped_frames", "missing_packets", "invalid_packets", "overwritten")))
    print(f"{fmt} {'PASS' if ok else 'CHECK'}: {len(seen)-1} complete frames in {elapsed:.3f} s, "
          f"{fps:.2f} fps, frame ID gaps={gaps}, packets={changes['packets']}, "
          f"missing packets (timed out)={changes['missing_packets']}, "
          f"missing packets (pending gaps)={pending_missing}, "
          f"dropped frames={changes['dropped_frames']}, invalid={changes['invalid_packets']}, "
          f"duplicates={changes['duplicates']}, queue evictions={changes['overwritten']}", flush=True)
    if not ok and (stats.last_drop or stats.last_invalid):
        print(stats.last_drop or stats.last_invalid)
    return ok


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--bind-ip", default="192.168.1.102")
    parser.add_argument("--board-ip", default="192.168.1.10")
    parser.add_argument("--port", type=int, default=1234)
    parser.add_argument("--seconds", type=float, default=30.0, help="Seconds per format (minimum 2)")
    parser.add_argument("--format", choices=["Z565", "ZRGB", "both"], default="both")
    parser.add_argument("--link-mbps", type=int, choices=(100, 1000),
                        help="Override the local Ethernet speed for the pass criterion only")
    args = parser.parse_args()
    if not 2 <= args.seconds <= 86400:
        parser.error("Use a duration between 2 and 86400 seconds")
    rx = UdpRgbZoomReceiver(args.bind_ip, args.port, args.board_ip)
    rx.start()
    try:
        deadline = time.monotonic() + 12.0
        while rx._socket is None:
            if time.monotonic() > deadline or not rx._thread.is_alive():
                raise RuntimeError("Cannot bind UDP. Close the viewer and check the PC IP. "
                                   + " ".join(rx.events.queue))
            time.sleep(0.01)
        modes = ["ZRGB", "Z565"] if args.format == "both" else [args.format]
        results = [measure(rx, fmt, args.seconds, choose_link(args.bind_ip, args.link_mbps)) for fmt in modes]
        return 0 if all(results) else 1
    except RuntimeError as exc:
        print(exc)
        return 1
    finally:
        rx.stop()


if __name__ == "__main__":
    raise SystemExit(main())
