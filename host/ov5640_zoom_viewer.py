#!/usr/bin/env python3
"""OV5640 FPGA Real-Time Bilinear Zoom UDP RGB888 Viewer."""

from __future__ import annotations

import argparse
import queue
import socket
import struct
import threading
import time
from dataclasses import dataclass, field
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

try:
    from PIL import Image, ImageTk
except ImportError as exc:  # pragma: no cover
    raise SystemExit("缺少 Pillow，请运行: python -m pip install Pillow") from exc


MAGIC = b"ZRGB"
HEADER = struct.Struct("!4sIHHHH")
CHUNK_SIZE = 1440
MAX_WIDTH = 1920
MAX_HEIGHT = 1080
MIN_WIDTH = 32
MIN_HEIGHT = 24
FRAME_TIMEOUT = 2.0

PRESETS = [
    ("160x120 (0.25x)", 160, 120),
    ("320x240 (0.5x)", 320, 240),
    ("480x360 (0.75x)", 480, 360),
    ("640x480 (1.0x 原图)", 640, 480),
    ("800x600 (1.25x)", 800, 600),
    ("1024x768 (1.6x)", 1024, 768),
    ("1280x720 (720p)", 1280, 720),
]


@dataclass
class PartialFrame:
    width: int
    height: int
    source: tuple[str, int]
    first_seen: float = field(default_factory=time.monotonic)
    chunks: dict[int, bytes] = field(default_factory=dict)

    @property
    def total_bytes(self) -> int:
        return self.width * self.height * 3

    @property
    def packet_count(self) -> int:
        return (self.total_bytes + CHUNK_SIZE - 1) // CHUNK_SIZE


@dataclass
class ReceiverStats:
    packets: int = 0
    bytes: int = 0
    frames: int = 0
    dropped_frames: int = 0
    invalid_packets: int = 0
    last_invalid: str = ""


class UdpRgbZoomReceiver:
    """Receive ZRGB packets from the FPGA and assemble complete RGB888 frames."""

    def __init__(self, bind_ip: str, port: int, board_ip: str) -> None:
        self.bind_ip = bind_ip
        self.port = port
        self.board_ip = board_ip
        self.frames: dict[int, PartialFrame] = {}
        self.stats = ReceiverStats()
        self.output: queue.Queue[tuple[int, int, int, bytes, tuple[str, int]]] = queue.Queue(maxsize=2)
        self.events: queue.Queue[str] = queue.Queue()
        self._stop = threading.Event()
        self._socket: socket.socket | None = None
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def send_command(self, payload: bytes) -> None:
        sock = self._socket
        if sock:
            try:
                sock.sendto(payload, (self.board_ip, self.port))
            except OSError as exc:
                self.events.put(f"控制命令发送失败: {exc}")

    def set_zoom_resolution(self, width: int, height: int) -> None:
        w = max(MIN_WIDTH, min(MAX_WIDTH, width))
        h = max(MIN_HEIGHT, min(MAX_HEIGHT, height))
        self.send_command(b"SZ" + struct.pack("!HH", w, h))
        self.events.put(f"已下发实时缩放目标分辨率: {w}×{h}")

    def stop(self) -> None:
        self.send_command(b"0")
        self._stop.set()
        if self._socket:
            try:
                self._socket.close()
            except OSError:
                pass
        if self._thread:
            self._thread.join(timeout=1.0)

    def _run(self) -> None:
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 * 1024 * 1024)
            sock.bind((self.bind_ip, self.port))
            sock.settimeout(0.2)
            self._socket = sock
            self.events.put(f"正在监听 {self.bind_ip}:{self.port}")
            self.send_command(b"1")
            while not self._stop.is_set():
                try:
                    payload, source = sock.recvfrom(65535)
                    self._accept(payload, source)
                except socket.timeout:
                    pass
                except OSError:
                    if not self._stop.is_set():
                        raise
                self._expire_frames()
        except OSError as exc:
            self.events.put(f"网络错误: {exc}")
        finally:
            self._socket = None

    def _accept(self, payload: bytes, source: tuple[str, int]) -> None:
        self.stats.packets += 1
        self.stats.bytes += len(payload)
        if len(payload) < HEADER.size:
            self.stats.invalid_packets += 1
            self.stats.last_invalid = self._describe_invalid(payload, source, "短包")
            return

        magic, frame_id, width, height, packet_id, chunk_length = HEADER.unpack_from(payload)
        chunk = payload[HEADER.size:]
        total_bytes = width * height * 3
        expected_count = (total_bytes + CHUNK_SIZE - 1) // CHUNK_SIZE if total_bytes else 0

        if (
            magic != MAGIC
            or not (MIN_WIDTH <= width <= MAX_WIDTH)
            or not (MIN_HEIGHT <= height <= MAX_HEIGHT)
            or not (0 < chunk_length <= CHUNK_SIZE)
            or len(chunk) != chunk_length
            or packet_id >= expected_count
        ):
            self.stats.invalid_packets += 1
            if magic != MAGIC:
                reason = f"头标记={magic!r}，应为 b'ZRGB'"
            elif not (MIN_WIDTH <= width <= MAX_WIDTH) or not (MIN_HEIGHT <= height <= MAX_HEIGHT):
                reason = f"分辨率异常={width}x{height}"
            elif not (0 < chunk_length <= CHUNK_SIZE):
                reason = f"分片长异常={chunk_length}"
            elif len(chunk) != chunk_length:
                reason = f"声明分片长={chunk_length}，实际={len(chunk)}"
            else:
                reason = f"分片序号越界={packet_id}/{expected_count}"
            self.stats.last_invalid = self._describe_invalid(payload, source, reason)
            return

        frame = self.frames.get(frame_id)
        if frame is None:
            frame = PartialFrame(width, height, source)
            self.frames[frame_id] = frame
        elif frame.width != width or frame.height != height:
            self.stats.dropped_frames += 1
            frame = PartialFrame(width, height, source)
            self.frames[frame_id] = frame

        frame.chunks[packet_id] = chunk
        if len(frame.chunks) != frame.packet_count:
            return

        try:
            rgb_bytes = b"".join(frame.chunks[i] for i in range(frame.packet_count))
        except KeyError:
            return
        del self.frames[frame_id]

        if len(rgb_bytes) != frame.total_bytes:
            self.stats.dropped_frames += 1
            return

        self.stats.frames += 1
        if self.output.full():
            try:
                self.output.get_nowait()
            except queue.Empty:
                pass
        self.output.put_nowait((frame_id, width, height, rgb_bytes, source))

    @staticmethod
    def _describe_invalid(payload: bytes, source: tuple[str, int], reason: str) -> str:
        prefix = payload[:24].hex(" ").upper()
        return (
            f"异常包: {reason} | 来源 {source[0]}:{source[1]} | "
            f"UDP载荷 {len(payload)} 字节 | 前24字节 {prefix}"
        )

    def _expire_frames(self) -> None:
        now = time.monotonic()
        stale = [key for key, frame in self.frames.items() if now - frame.first_seen > FRAME_TIMEOUT]
        for key in stale:
            del self.frames[key]
            self.stats.dropped_frames += 1


class ZoomViewer(tk.Tk):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__()
        self.title("OV5640 FPGA 实时双线性缩放图传上位机")
        self.geometry("1160x760")
        self.minsize(780, 520)
        self.configure(bg="#15181d")

        self.receiver = UdpRgbZoomReceiver(args.bind_ip, args.port, args.board_ip)
        self.last_image: Image.Image | None = None
        self.photo: ImageTk.PhotoImage | None = None
        self.frame_times: list[float] = []
        self.last_bytes = 0
        self.last_rate_time = time.monotonic()
        self.rate_mbps = 0.0

        self.status = tk.StringVar(value="准备就绪")
        self.stats_text = tk.StringVar(value="等待图像数据…")
        self.preset_var = tk.StringVar(value=PRESETS[3][0])
        self.width_var = tk.StringVar(value="640")
        self.height_var = tk.StringVar(value="480")

        self._build_ui(args)
        self.protocol("WM_DELETE_WINDOW", self.close)
        self.receiver.start()
        self.after(30, self.poll)

    def _build_ui(self, args: argparse.Namespace) -> None:
        top_bar = ttk.Frame(self, padding=(8, 6))
        top_bar.pack(fill="x")
        ttk.Label(top_bar, text=f"FPGA {args.board_ip} → 本机 {args.bind_ip}:{args.port}").pack(side="left")
        ttk.Button(top_bar, text="截图", command=self.snapshot).pack(side="right", padx=3)
        ttk.Button(top_bar, text="停止", command=lambda: self.receiver.send_command(b"0")).pack(side="right", padx=3)
        ttk.Button(top_bar, text="开始", command=lambda: self.receiver.send_command(b"1")).pack(side="right", padx=3)

        zoom_bar = ttk.Frame(self, padding=(8, 4))
        zoom_bar.pack(fill="x")
        ttk.Label(zoom_bar, text="实时缩放预设:").pack(side="left")
        preset_box = ttk.Combobox(
            zoom_bar,
            textvariable=self.preset_var,
            values=[p[0] for p in PRESETS],
            state="readonly",
            width=20,
        )
        preset_box.pack(side="left", padx=(4, 10))
        preset_box.bind("<<ComboboxSelected>>", self._on_preset_selected)

        ttk.Label(zoom_bar, text="宽:").pack(side="left")
        ttk.Entry(zoom_bar, textvariable=self.width_var, width=6).pack(side="left", padx=(2, 6))
        ttk.Label(zoom_bar, text="高:").pack(side="left")
        ttk.Entry(zoom_bar, textvariable=self.height_var, width=6).pack(side="left", padx=(2, 8))
        ttk.Button(zoom_bar, text="应用缩放", command=self._apply_custom_zoom).pack(side="left")

        self.canvas = tk.Canvas(self, bg="#0b0d10", highlightthickness=0)
        self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<Configure>", lambda _event: self._draw())

        bottom = ttk.Frame(self, padding=(10, 6))
        bottom.pack(fill="x")
        ttk.Label(bottom, textvariable=self.status).pack(side="left")
        ttk.Label(bottom, textvariable=self.stats_text).pack(side="right")

    def _on_preset_selected(self, _event: object) -> None:
        label = self.preset_var.get()
        for name, w, h in PRESETS:
            if name == label:
                self.width_var.set(str(w))
                self.height_var.set(str(h))
                self.receiver.set_zoom_resolution(w, h)
                break

    def _apply_custom_zoom(self) -> None:
        try:
            w = int(self.width_var.get().strip())
            h = int(self.height_var.get().strip())
        except ValueError:
            messagebox.showwarning("参数无效", "请输入整数宽高。")
            return
        if not (MIN_WIDTH <= w <= MAX_WIDTH and MIN_HEIGHT <= h <= MAX_HEIGHT):
            messagebox.showwarning(
                "范围越界",
                f"输出宽范围为 {MIN_WIDTH}~{MAX_WIDTH}，高范围为 {MIN_HEIGHT}~{MAX_HEIGHT}。",
            )
            return
        self.receiver.set_zoom_resolution(w, h)

    def poll(self) -> None:
        try:
            while True:
                self.status.set(self.receiver.events.get_nowait())
        except queue.Empty:
            pass

        newest = None
        try:
            while True:
                newest = self.receiver.output.get_nowait()
        except queue.Empty:
            pass

        if newest:
            frame_id, width, height, rgb_bytes, source = newest
            self.last_image = Image.frombytes("RGB", (width, height), rgb_bytes)
            now = time.monotonic()
            self.frame_times = [t for t in self.frame_times if now - t <= 1.0]
            self.frame_times.append(now)
            self.status.set(f"画面正常 | 帧 #{frame_id} | {width}×{height} | 来源 {source[0]}:{source[1]}")
            self._draw()

        self._update_stats()
        self.after(30, self.poll)

    def _draw(self) -> None:
        if not self.last_image:
            self.canvas.delete("all")
            self.canvas.create_text(
                self.canvas.winfo_width() / 2,
                self.canvas.winfo_height() / 2,
                text="等待 FPGA 实时缩放视频流…",
                fill="#8b949e",
                font=("Segoe UI", 18),
            )
            return
        width = max(1, self.canvas.winfo_width())
        height = max(1, self.canvas.winfo_height())
        image = self.last_image.copy()
        image.thumbnail((width, height), Image.Resampling.NEAREST)
        self.photo = ImageTk.PhotoImage(image)
        self.canvas.delete("all")
        self.canvas.create_image(width // 2, height // 2, image=self.photo, anchor="center")

    def _update_stats(self) -> None:
        now = time.monotonic()
        elapsed = now - self.last_rate_time
        stats = self.receiver.stats
        if elapsed >= 0.5:
            self.rate_mbps = (stats.bytes - self.last_bytes) * 8 / elapsed / 1_000_000
            self.last_bytes, self.last_rate_time = stats.bytes, now
        size = f"{self.last_image.width}×{self.last_image.height}" if self.last_image else "--"
        self.stats_text.set(
            f"{size} | {len(self.frame_times)} FPS | {self.rate_mbps:.2f} Mb/s | "
            f"完成 {stats.frames} | 丢帧 {stats.dropped_frames} | 异常包 {stats.invalid_packets}"
        )
        if stats.invalid_packets and not stats.frames and stats.last_invalid:
            self.status.set(stats.last_invalid)

    def snapshot(self) -> None:
        if not self.last_image:
            messagebox.showinfo("截图", "当前还没有收到图像。")
            return
        filename = filedialog.asksaveasfilename(
            defaultextension=".png",
            filetypes=[("PNG", "*.png"), ("JPEG", "*.jpg")],
            initialfile=time.strftime("ov5640_zoom_%Y%m%d_%H%M%S.png"),
        )
        if filename:
            self.last_image.save(filename)
            self.status.set(f"截图已保存: {filename}")

    def close(self) -> None:
        self.receiver.stop()
        self.destroy()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="OV5640 FPGA 实时双线性缩放 UDP 上位机")
    parser.add_argument("--board-ip", default="192.168.1.10", help="FPGA IP")
    parser.add_argument("--bind-ip", default="192.168.1.102", help="本机监听 IP")
    parser.add_argument("--port", type=int, default=1234, help="UDP 端口")
    return parser.parse_args()


if __name__ == "__main__":
    ZoomViewer(parse_args()).mainloop()
