"""Local 720p replay. Use --gui to exercise the hidden Tk rendering path."""

from __future__ import annotations

import argparse
import multiprocessing as mp
import socket
import struct
import time

WIDTH, HEIGHT = 1280, 720
PERIOD_NS = 1666 * 8  # 125 MHz GMII, 144 extra clocks after a full packet


def send(port, magic, count, fps, blocks):
    # Prebuild packet payloads in a separate process and only update frame_id.
    packets = [
        bytearray(struct.pack("!4sIHHHH", magic, 0, WIDTH, HEIGHT, index, 1440)
                  + struct.pack("!H", index) * 720)
        for index in range(blocks)
    ]
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.connect(("127.0.0.1", port))
        clock = time.perf_counter_ns
        start = clock()
        for fid in range(1, count + 1):
            due = start + round((fid - 1) * 1e9 / fps)
            for packet in packets:
                struct.pack_into("!I", packet, 4, fid)
                while clock() < due:
                    pass
                sock.send(packet)
                due += PERIOD_NS
        elapsed = (clock() - start) / 1e9
        print(f"{magic.decode()} sent {count * blocks} packets in {elapsed:.3f}s "
              f"({count / elapsed:.2f} fps)", flush=True)


def replay(args, magic):
    from ov5640_zoom_viewer import UdpRgbZoomReceiver, ZoomViewer

    app = None
    if args.gui:
        app = ZoomViewer(argparse.Namespace(bind_ip="127.0.0.1", port=0, board_ip="127.0.0.1"))
        app.withdraw()
        # A withdrawn canvas reports 1x1. Exercise the real resize + PhotoImage
        # path at an explicit size without opening a window on the desktop.
        app.canvas.winfo_width = lambda: 1120
        app.canvas.winfo_height = lambda: 630
        rx = app.receiver
    else:
        rx = UdpRgbZoomReceiver("127.0.0.1", 0, "127.0.0.1")
        rx.start()
    try:
        deadline = time.monotonic() + 3
        while rx._socket is None and time.monotonic() < deadline:
            time.sleep(0.01)
        assert rx._socket is not None, list(rx.events.queue)
        port = rx._socket.getsockname()[1]
        blocks = WIDTH * HEIGHT * (2 if magic == b"Z565" else 3) // 1440
        worker = mp.Process(target=send, args=(port, magic, args.count, args.fps, blocks), daemon=True)
        worker.start()
        try:
            if app:
                def wait_sender():
                    if worker.is_alive():
                        app.after(5, wait_sender)
                    else:
                        app.quit()
                app.after(5, wait_sender)
                app.mainloop()
            worker.join()
            assert worker.exitcode == 0, worker.exitcode
        finally:
            if worker.is_alive():
                worker.terminate()
                worker.join()
            worker.close()

        stats = rx.stats
        pending = args.count - stats.frames
        deadline = time.monotonic() + 2.5
        while time.monotonic() < deadline:
            if app:
                app.update()
            if stats.frames == args.count and (not app or app.rendered_frames + stats.overwritten == args.count):
                break
            time.sleep(0.005)
        skipped = stats.overwritten if app else None
        print(f"{magic.decode()} complete {stats.frames}/{args.count}, "
              f"pending at sender exit {pending}, missing {args.count * blocks - stats.packets}, "
              f"rendered {app.rendered_frames if app else None}, display skipped {skipped}", flush=True)
        assert stats.frames == args.count and stats.packets == args.count * blocks, stats
        assert not (stats.invalid_packets or stats.dropped_frames or stats.duplicates), stats
        if app:
            assert app.rendered_frames + stats.overwritten == args.count
            assert app.last_image.size == (WIDTH, HEIGHT)
            assert (app.photo.width(), app.photo.height()) == (1120, 630)
    finally:
        if app:
            for timer in app.tk.call("after", "info"):
                app.after_cancel(timer)
            app.close()
            assert not app._decoder.is_alive()
        else:
            rx.stop()
        assert rx._thread is not None and not rx._thread.is_alive()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gui", action="store_true")
    parser.add_argument("--count", type=int, default=90)
    parser.add_argument("--fps", type=float, default=30)
    args = parser.parse_args()
    if args.count < 1 or args.fps <= 0:
        parser.error("count and fps must be positive")
    for mode in (b"Z565", b"ZRGB"):
        replay(args, mode)
