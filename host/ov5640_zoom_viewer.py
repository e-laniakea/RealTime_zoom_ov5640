#!/usr/bin/env python3
"""OV5640 FPGA Real-Time Affine Rotation & Stepless Zoom UDP Viewer (ZRGB / Z565)."""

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

from receive_rgb_udp import (
    CHUNK_SIZE,
    HEADER,
    MAGIC_565,
    MAGIC_888,
    build_affine_command,
    decode_rgb565_to_rgb888,
)


MAGIC = MAGIC_888
SUPPORTED_MAGICS = (MAGIC_888, MAGIC_565)
MAX_WIDTH = 1920
MAX_HEIGHT = 1080
MIN_WIDTH = 32
MIN_HEIGHT = 24
FRAME_TIMEOUT = 2.0

PRESETS = [
    ("320x240", 320, 240),
    ("480x360", 480, 360),
    ("640x480 (VGA)", 640, 480),
    ("800x600 (SVGA)", 800, 600),
    ("1024x768 (XGA)", 1024, 768),
    ("1280x720 (720p)", 1280, 720),
]

TARGET_OPTIONS = [
    ("同步 HDMI + PC", 0x03),
    ("仅 PC (UDP)", 0x01),
    ("仅 HDMI (1024x768)", 0x02),
]


@dataclass
class ChannelConfig:
    rot_enabled: bool = True
    angle_deg: float = 0.0
    zoom_enabled: bool = True
    zoom: float = 1.0
    width: int = 640
    height: int = 480
    fmt_rgb565: bool = False


@dataclass
class PartialFrame:
    width: int
    height: int
    source: tuple[str, int]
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


@dataclass
class ReceiverStats:
    packets: int = 0
    bytes: int = 0
    frames: int = 0
    dropped_frames: int = 0
    invalid_packets: int = 0
    last_invalid: str = ""
    last_magic: str = "ZRGB"


class UdpRgbZoomReceiver:
    """Receive ZRGB (RGB888) and Z565 (RGB565) UDP frames and send SZ/AF commands."""

    def __init__(self, bind_ip: str, port: int, board_ip: str) -> None:
        self.bind_ip = bind_ip
        self.port = port
        self.board_ip = board_ip
        self.frames: dict[int, PartialFrame] = {}
        self.stats = ReceiverStats()
        self.output: queue.Queue[tuple[int, int, int, bytes, tuple[str, int], str]] = queue.Queue(maxsize=2)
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
        self.events.put(f"已下发 SZ 目标分辨率: {w}×{h}")

    def set_affine(
        self,
        target_mask: int,
        fmt_rgb565: bool,
        width: int,
        height: int,
        angle_deg: float,
        zoom: float,
        rot_enabled: bool = True,
        zoom_enabled: bool = True,
    ) -> None:
        w = max(MIN_WIDTH, min(MAX_WIDTH, int(width)))
        h = max(MIN_HEIGHT, min(MAX_HEIGHT, int(height)))
        cmd = build_affine_command(
            target_mask=target_mask,
            fmt_rgb565=fmt_rgb565,
            width=w,
            height=h,
            angle_deg=angle_deg,
            zoom=zoom,
            rot_enabled=rot_enabled,
            zoom_enabled=zoom_enabled,
        )
        self.send_command(cmd)
        target_name = {0x01: "仅PC", 0x02: "仅HDMI", 0x03: "HDMI+PC"}.get(target_mask & 0x03, "自定义")
        fmt_name = "RGB565" if fmt_rgb565 else "RGB888"
        eff_ang = angle_deg if rot_enabled else 0.0
        eff_zm = zoom if zoom_enabled else 1.0
        self.events.put(
            f"已下发 AF [{target_name}] {w}×{h} | 旋转 {eff_ang:.1f}° | 缩放 {eff_zm:.2f}× | {fmt_name}"
        )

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
            if hasattr(socket, "SIO_UDP_CONNRESET"):
                sock.ioctl(socket.SIO_UDP_CONNRESET, False)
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
                except (socket.timeout, ConnectionResetError):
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
        bpp = 2 if magic == MAGIC_565 else 3
        total_bytes = width * height * bpp
        expected_count = (total_bytes + CHUNK_SIZE - 1) // CHUNK_SIZE if total_bytes else 0

        if (
            magic not in SUPPORTED_MAGICS
            or not (MIN_WIDTH <= width <= MAX_WIDTH)
            or not (MIN_HEIGHT <= height <= MAX_HEIGHT)
            or not (0 < chunk_length <= CHUNK_SIZE)
            or len(chunk) != chunk_length
            or packet_id >= expected_count
        ):
            self.stats.invalid_packets += 1
            if magic not in SUPPORTED_MAGICS:
                reason = f"头标记={magic!r}，应为 ZRGB 或 Z565"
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
            frame = PartialFrame(width, height, source, magic)
            self.frames[frame_id] = frame
        elif frame.width != width or frame.height != height or frame.magic != magic:
            self.stats.dropped_frames += 1
            frame = PartialFrame(width, height, source, magic)
            self.frames[frame_id] = frame

        frame.chunks[packet_id] = chunk
        if len(frame.chunks) != frame.packet_count:
            return

        try:
            raw_bytes = b"".join(frame.chunks[i] for i in range(frame.packet_count))
        except KeyError:
            return
        del self.frames[frame_id]

        if len(raw_bytes) != frame.total_bytes:
            self.stats.dropped_frames += 1
            return

        rgb_bytes = decode_rgb565_to_rgb888(raw_bytes) if magic == MAGIC_565 else raw_bytes
        magic_str = magic.decode("ascii")
        self.stats.frames += 1
        self.stats.last_magic = magic_str
        if self.output.full():
            try:
                self.output.get_nowait()
            except queue.Empty:
                pass
        self.output.put_nowait((frame_id, width, height, rgb_bytes, source, magic_str))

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
        self.title("OV5640 FPGA 实时旋转与无级缩放图传上位机")
        self.geometry("1220x800")
        self.minsize(860, 580)
        self.configure(bg="#15181d")

        self.receiver = UdpRgbZoomReceiver(args.bind_ip, args.port, args.board_ip)
        self.last_image: Image.Image | None = None
        self.photo: ImageTk.PhotoImage | None = None
        self.frame_times: list[float] = []
        self.last_bytes = 0
        self.last_rate_time = time.monotonic()
        self.rate_mbps = 0.0
        self._pending_af_job: str | None = None
        self._loading_ui = False

        self.pc_cfg = ChannelConfig()
        self.hdmi_cfg = ChannelConfig(width=1024, height=768, fmt_rgb565=True)

        self.status = tk.StringVar(value="准备就绪")
        self.stats_text = tk.StringVar(value="等待图像数据…")
        self.channel_summary = tk.StringVar()

        self.target_var = tk.StringVar(value=TARGET_OPTIONS[0][0])
        self.fmt_var = tk.StringVar(value="RGB888 (ZRGB)")
        self.preset_var = tk.StringVar(value=PRESETS[2][0])
        self.width_var = tk.StringVar(value="640")
        self.height_var = tk.StringVar(value="480")

        self.rot_en_var = tk.BooleanVar(value=True)
        self.angle_var = tk.DoubleVar(value=0.0)
        self.angle_label_var = tk.StringVar(value="0.0°")

        self.zoom_en_var = tk.BooleanVar(value=True)
        self.zoom_var = tk.DoubleVar(value=1.0)
        self.zoom_label_var = tk.StringVar(value="1.00×")

        self._build_ui(args)
        self._refresh_channel_summary()
        self.protocol("WM_DELETE_WINDOW", self.close)
        self.receiver.start()
        self.after(30, self.poll)

    def _build_ui(self, args: argparse.Namespace) -> None:
        top_bar = ttk.Frame(self, padding=(8, 6))
        top_bar.pack(fill="x")
        ttk.Label(top_bar, text=f"FPGA {args.board_ip} → 本机 {args.bind_ip}:{args.port}").pack(side="left")
        ttk.Button(top_bar, text="截图", command=self.snapshot).pack(side="right", padx=3)
        ttk.Button(top_bar, text="停止UDP", command=lambda: self.receiver.send_command(b"0")).pack(side="right", padx=3)
        ttk.Button(top_bar, text="开始UDP", command=lambda: self.receiver.send_command(b"1")).pack(side="right", padx=3)

        # Row 2: Target channel + UDP viewport resolution + Pixel format
        row2 = ttk.Frame(self, padding=(8, 4))
        row2.pack(fill="x")
        ttk.Label(row2, text="下发通道:").pack(side="left")
        target_box = ttk.Combobox(
            row2,
            textvariable=self.target_var,
            values=[item[0] for item in TARGET_OPTIONS],
            state="readonly",
            width=18,
        )
        target_box.pack(side="left", padx=(4, 12))
        target_box.bind("<<ComboboxSelected>>", self._on_target_changed)

        ttk.Label(row2, text="PC视口:").pack(side="left")
        preset_box = ttk.Combobox(
            row2,
            textvariable=self.preset_var,
            values=[p[0] for p in PRESETS],
            state="readonly",
            width=16,
        )
        preset_box.pack(side="left", padx=(4, 8))
        preset_box.bind("<<ComboboxSelected>>", self._on_preset_selected)

        ttk.Label(row2, text="宽:").pack(side="left")
        ttk.Entry(row2, textvariable=self.width_var, width=6).pack(side="left", padx=(2, 6))
        ttk.Label(row2, text="高:").pack(side="left")
        ttk.Entry(row2, textvariable=self.height_var, width=6).pack(side="left", padx=(2, 6))
        ttk.Button(row2, text="应用视口", command=self._apply_custom_size).pack(side="left", padx=(0, 12))

        ttk.Label(row2, text="UDP格式:").pack(side="left")
        fmt_box = ttk.Combobox(
            row2,
            textvariable=self.fmt_var,
            values=["RGB888 (ZRGB)", "RGB565 (Z565)"],
            state="readonly",
            width=15,
        )
        fmt_box.pack(side="left", padx=(4, 0))
        fmt_box.bind("<<ComboboxSelected>>", lambda _e: self._send_affine_now())

        # Row 3: Independent rotation & stepless zoom controls
        row3 = ttk.Frame(self, padding=(8, 4))
        row3.pack(fill="x")

        ttk.Checkbutton(
            row3, text="启用旋转", variable=self.rot_en_var, command=self._send_affine_now
        ).pack(side="left")
        rot_scale = ttk.Scale(
            row3, from_=0.0, to=360.0, variable=self.angle_var, command=self._on_angle_slide, length=200
        )
        rot_scale.pack(side="left", padx=(6, 4))
        ttk.Label(row3, textvariable=self.angle_label_var, width=7).pack(side="left")
        for deg in (0, 90, 180, 270):
            ttk.Button(row3, text=f"{deg}°", width=4, command=lambda d=deg: self._set_angle(float(d))).pack(
                side="left", padx=1
            )

        ttk.Separator(row3, orient="vertical").pack(side="left", fill="y", padx=10)

        ttk.Checkbutton(
            row3, text="启用无级缩放", variable=self.zoom_en_var, command=self._send_affine_now
        ).pack(side="left")
        zoom_scale = ttk.Scale(
            row3, from_=0.25, to=4.0, variable=self.zoom_var, command=self._on_zoom_slide, length=190
        )
        zoom_scale.pack(side="left", padx=(6, 4))
        ttk.Label(row3, textvariable=self.zoom_label_var, width=6).pack(side="left")
        ttk.Button(row3, text="1.0×", width=4, command=lambda: self._set_zoom(1.0)).pack(side="left", padx=2)

        self.canvas = tk.Canvas(self, bg="#0b0d10", highlightthickness=0)
        self.canvas.pack(fill="both", expand=True)
        self.canvas.bind("<Configure>", lambda _event: self._draw())

        bottom = ttk.Frame(self, padding=(10, 6))
        bottom.pack(fill="x")
        ttk.Label(bottom, textvariable=self.status).pack(side="left")
        ttk.Label(bottom, textvariable=self.stats_text).pack(side="right")

        summary_bar = ttk.Frame(self, padding=(10, 2))
        summary_bar.pack(fill="x")
        ttk.Label(summary_bar, textvariable=self.channel_summary).pack(side="left")

    def _current_target_mask(self) -> int:
        label = self.target_var.get()
        for name, mask in TARGET_OPTIONS:
            if name == label:
                return mask
        return 0x03

    def _on_target_changed(self, _event: object) -> None:
        mask = self._current_target_mask()
        cfg = self.hdmi_cfg if mask == 0x02 else self.pc_cfg
        self._loading_ui = True
        try:
            self.rot_en_var.set(cfg.rot_enabled)
            self.angle_var.set(cfg.angle_deg)
            self.angle_label_var.set(f"{cfg.angle_deg:.1f}°")
            self.zoom_en_var.set(cfg.zoom_enabled)
            self.zoom_var.set(cfg.zoom)
            self.zoom_label_var.set(f"{cfg.zoom:.2f}×")
            if mask != 0x02:
                self.width_var.set(str(self.pc_cfg.width))
                self.height_var.set(str(self.pc_cfg.height))
                self.fmt_var.set("RGB565 (Z565)" if self.pc_cfg.fmt_rgb565 else "RGB888 (ZRGB)")
        finally:
            self._loading_ui = False

    def _on_angle_slide(self, value: str) -> None:
        if self._loading_ui:
            return
        ang = round(float(value), 1)
        self.angle_label_var.set(f"{ang:.1f}°")
        self._schedule_affine()

    def _on_zoom_slide(self, value: str) -> None:
        if self._loading_ui:
            return
        zm = round(float(value), 2)
        self.zoom_label_var.set(f"{zm:.2f}×")
        self._schedule_affine()

    def _set_angle(self, deg: float) -> None:
        self.angle_var.set(deg)
        self.angle_label_var.set(f"{deg:.1f}°")
        self._send_affine_now()

    def _set_zoom(self, zoom: float) -> None:
        self.zoom_var.set(zoom)
        self.zoom_label_var.set(f"{zoom:.2f}×")
        self._send_affine_now()

    def _schedule_affine(self) -> None:
        if self._pending_af_job is not None:
            self.after_cancel(self._pending_af_job)
        self._pending_af_job = self.after(40, self._send_affine_now)

    def _on_preset_selected(self, _event: object) -> None:
        label = self.preset_var.get()
        for name, w, h in PRESETS:
            if name == label:
                self.width_var.set(str(w))
                self.height_var.set(str(h))
                self._send_affine_now()
                break

    def _apply_custom_size(self) -> None:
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
        self._send_affine_now()

    def _send_affine_now(self) -> None:
        if self._pending_af_job is not None:
            self.after_cancel(self._pending_af_job)
            self._pending_af_job = None
        try:
            w = int(self.width_var.get().strip())
            h = int(self.height_var.get().strip())
        except ValueError:
            w, h = self.pc_cfg.width, self.pc_cfg.height
        w = max(MIN_WIDTH, min(MAX_WIDTH, w))
        h = max(MIN_HEIGHT, min(MAX_HEIGHT, h))
        fmt_565 = "Z565" in self.fmt_var.get()
        rot_en = self.rot_en_var.get()
        zoom_en = self.zoom_en_var.get()
        ang = round(float(self.angle_var.get()), 1)
        zm = round(float(self.zoom_var.get()), 2)
        mask = self._current_target_mask()

        if mask & 0x01:
            self.pc_cfg = ChannelConfig(rot_en, ang, zoom_en, zm, w, h, fmt_565)
        if mask & 0x02:
            self.hdmi_cfg = ChannelConfig(rot_en, ang, zoom_en, zm, 1024, 768, True)

        self._refresh_channel_summary()
        self.receiver.set_affine(mask, fmt_565, w, h, ang, zm, rot_en, zoom_en)

    def _refresh_channel_summary(self) -> None:
        pc_ang = self.pc_cfg.angle_deg if self.pc_cfg.rot_enabled else 0.0
        pc_zm = self.pc_cfg.zoom if self.pc_cfg.zoom_enabled else 1.0
        pc_fmt = "Z565" if self.pc_cfg.fmt_rgb565 else "ZRGB"
        hd_ang = self.hdmi_cfg.angle_deg if self.hdmi_cfg.rot_enabled else 0.0
        hd_zm = self.hdmi_cfg.zoom if self.hdmi_cfg.zoom_enabled else 1.0
        self.channel_summary.set(
            f"PC通道: {self.pc_cfg.width}×{self.pc_cfg.height} {pc_fmt} 旋转{pc_ang:.1f}° 缩放{pc_zm:.2f}×   |   "
            f"HDMI_B通道(仅输出): 1024×768 旋转{hd_ang:.1f}° 缩放{hd_zm:.2f}×"
        )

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
            frame_id, width, height, rgb_bytes, source, magic_str = newest
            self.last_image = Image.frombytes("RGB", (width, height), rgb_bytes)
            now = time.monotonic()
            self.frame_times = [t for t in self.frame_times if now - t <= 1.0]
            self.frame_times.append(now)
            self.status.set(
                f"画面正常 | {magic_str} | 帧 #{frame_id} | {width}×{height} | 来源 {source[0]}:{source[1]}"
            )
            self._draw()

        self._update_stats()
        self.after(30, self.poll)

    def _draw(self) -> None:
        if not self.last_image:
            self.canvas.delete("all")
            self.canvas.create_text(
                self.canvas.winfo_width() / 2,
                self.canvas.winfo_height() / 2,
                text="等待 FPGA 旋转缩放视频流…",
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
        size = f"{self.last_image.width}×{self.last_image.height} {stats.last_magic}" if self.last_image else "--"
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
            initialfile=time.strftime("ov5640_warp_%Y%m%d_%H%M%S.png"),
        )
        if filename:
            self.last_image.save(filename)
            self.status.set(f"截图已保存: {filename}")

    def close(self) -> None:
        self.receiver.stop()
        self.destroy()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="OV5640 FPGA 实时旋转与无级缩放 UDP 上位机")
    parser.add_argument("--board-ip", default="192.168.1.10", help="FPGA IP")
    parser.add_argument("--bind-ip", default="192.168.1.102", help="本机监听 IP")
    parser.add_argument("--port", type=int, default=1234, help="UDP 端口")
    return parser.parse_args()


if __name__ == "__main__":
    ZoomViewer(parse_args()).mainloop()
