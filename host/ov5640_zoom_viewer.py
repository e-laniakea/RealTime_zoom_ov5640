#!/usr/bin/env python3
"""OV5640 FPGA Real-Time Affine Rotation & Stepless Zoom UDP Viewer (ZRGB / Z565)."""

from __future__ import annotations

import argparse
from collections import deque
import ctypes
import queue
import socket
import struct
import sys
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
    rgb565_image,
)
from link_speed import fps_budget, link_profile, wired_link_mbps


MAGIC = MAGIC_888
SUPPORTED_MAGICS = (MAGIC_888, MAGIC_565)
MAX_WIDTH = 1920
MAX_HEIGHT = 1080
MIN_WIDTH = 32
MIN_HEIGHT = 24
FRAME_TIMEOUT = 2.0
RETRY_SECONDS = 2.0
MAX_PARTIAL_FRAMES = 128

PRESETS = [
    ("320x240", 320, 240),
    ("480x360", 480, 360),
    ("640x480 (VGA)", 640, 480),
    ("800x600 (SVGA)", 800, 600),
    ("1024x768 (XGA)", 1024, 768),
    ("1280x720 (720p)", 1280, 720),
    ("1920x1080 (输出)", 1920, 1080),
]

TARGET_OPTIONS = [
    ("同步 HDMI + PC", 0x03),
    ("仅 PC (UDP)", 0x01),
    ("仅 HDMI (1024x768)", 0x02),
]


def udp_errors() -> int | None:
    """Windows MIB_UDPSTATS.dwInErrors, all IPv4 sockets on this PC."""
    if sys.platform != "win32":
        return None
    stats = (ctypes.c_uint32 * 5)()
    try:
        if ctypes.windll.iphlpapi.GetUdpStatistics(ctypes.byref(stats)) == 0:
            return stats[2]
    except (OSError, AttributeError):
        pass
    return None


@dataclass
class ChannelConfig:
    rot_enabled: bool = True
    angle_deg: float = 0.0
    zoom_enabled: bool = True
    zoom: float = 1.0
    width: int = 1280
    height: int = 720
    fmt_rgb565: bool = True


@dataclass
class PartialFrame:
    width: int
    height: int
    source: tuple[str, int]
    magic: bytes = MAGIC_888
    first_seen: float = field(default_factory=time.monotonic)
    chunks: list[bytes] = field(init=False)
    received: int = 0

    def __post_init__(self) -> None:
        # Allocate only the references. A missing packet has no pixel storage.
        self.chunks = [b""] * self.packet_count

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
    timeouts: int = 0
    missing_packets: int = 0
    duplicates: int = 0
    conflicts: int = 0
    bad_lengths: int = 0
    overwritten: int = 0
    last_drop: str = ""
    rcvbuf: int = 0


class UdpRgbZoomReceiver:
    """Receive ZRGB (RGB888) and Z565 (RGB565) UDP frames and send SZ/AF commands."""

    def __init__(self, bind_ip: str, port: int, board_ip: str) -> None:
        self.bind_ip = bind_ip
        self.port = port
        self.board_ip = board_ip
        self.frames: dict[int, PartialFrame] = {}
        self.stats = ReceiverStats()
        self._completed = deque(maxlen=64)
        self._next_expire = 0.0
        # Keep the original wire format on this queue. Decode only the frame
        # that will actually be displayed, outside the socket thread.
        # Four frames absorb short scheduler stalls. If display really falls
        # behind, evict the oldest complete image without blocking recvfrom.
        self.output: queue.Queue[tuple[int, int, int, bytes, tuple[str, int], str]] = queue.Queue(maxsize=4)
        self.events: queue.Queue[str] = queue.Queue()
        self._control_lock = threading.Lock()
        self.stream_enabled = True
        self.last_valid_packet = time.monotonic()
        self._next_stop = 0.0
        self._rebind = threading.Event()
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
        # Preserve the user's intent even while Windows has no bind address.
        with self._control_lock:
            if payload in (b"0", b"1"):
                self.stream_enabled = payload == b"1"
                self._next_stop = time.monotonic() + RETRY_SECONDS
            self._send(payload)

    def _send(self, payload: bytes) -> None:
        sock = self._socket
        if sock and self.port:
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
        sock = self._socket
        if sock:
            try:
                sock.close()
            except OSError:
                pass
        if self._thread:
            self._thread.join(timeout=1.0)

    def _run(self) -> None:
        first_bind = True
        last_error = ""
        while not self._stop.is_set():
            self._rebind.clear()
            try:
                with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                    self._configure_socket(sock)
                    self._socket = sock
                    last_error = ""
                    self.events.put(f"正在监听 {self.bind_ip}:{self.port}")
                    with self._control_lock:
                        if first_bind and self.stream_enabled and not self._stop.is_set():
                            self._send(b"1")
                    first_bind = False
                    self._receive(sock)
            except OSError as exc:
                if not self._stop.is_set() and last_error != str(exc):
                    self.events.put(f"网络不可用，正在重试绑定 {self.bind_ip}:{self.port} · {exc}")
                    last_error = str(exc)
            finally:
                self._socket = None
            self._expire_frames()
            self._stop.wait(1.0)

    def _configure_socket(self, sock: socket.socket) -> None:
        if hasattr(socket, "SIO_UDP_CONNRESET"):
            sock.ioctl(socket.SIO_UDP_CONNRESET, False)
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 32 * 1024 * 1024)
        except OSError:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 8 * 1024 * 1024)
        self.stats.rcvbuf = sock.getsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF)
        sock.bind((self.bind_ip, self.port))
        # Python's positive timeout performs select() before every read.
        # Winsock can wait in recvfrom itself, including the idle timeout
        # needed to expire incomplete frames after the stream stops.
        if sys.platform == "win32":
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVTIMEO, 200)
        else:
            sock.settimeout(0.2)

    def _receive(self, sock: socket.socket) -> None:
        buffer = memoryview(bytearray(65535))
        receive = sock.recvfrom_into
        accept = self._accept
        while not self._stop.is_set() and not self._rebind.is_set():
            try:
                size, source = receive(buffer)
                accept(buffer[:size], source)
            except (socket.timeout, TimeoutError, ConnectionResetError):
                pass
            if time.monotonic() >= self._next_expire:
                self._expire_frames()

    def _accept(self, payload: bytes | memoryview, source: tuple[str, int]) -> None:
        self.stats.packets += 1
        self.stats.bytes += len(payload)
        if len(payload) < HEADER.size:
            self.stats.invalid_packets += 1
            self.stats.last_invalid = self._describe_invalid(payload, source, "短包")
            return

        magic, frame_id, width, height, packet_id, chunk_length = HEADER.unpack_from(payload)
        actual_length = len(payload) - HEADER.size
        bpp = 2 if magic == MAGIC_565 else 3
        total_bytes = width * height * bpp
        expected_count = (total_bytes + CHUNK_SIZE - 1) // CHUNK_SIZE if total_bytes else 0

        if (
            magic not in SUPPORTED_MAGICS
            or not (MIN_WIDTH <= width <= MAX_WIDTH)
            or not (MIN_HEIGHT <= height <= MAX_HEIGHT)
            or not (0 < chunk_length <= CHUNK_SIZE)
            or actual_length != chunk_length
            or packet_id >= expected_count
        ):
            self.stats.invalid_packets += 1
            if magic not in SUPPORTED_MAGICS:
                reason = f"头标记={magic!r}，应为 ZRGB 或 Z565"
            elif not (MIN_WIDTH <= width <= MAX_WIDTH) or not (MIN_HEIGHT <= height <= MAX_HEIGHT):
                reason = f"分辨率异常={width}x{height}"
            elif not (0 < chunk_length <= CHUNK_SIZE):
                reason = f"分片长异常={chunk_length}"
            elif actual_length != chunk_length:
                reason = f"声明分片长={chunk_length}，实际={actual_length}"
            else:
                reason = f"分片序号越界={packet_id}/{expected_count}"
            self.stats.last_invalid = self._describe_invalid(payload, source, reason)
            return

        if chunk_length != min(CHUNK_SIZE, total_bytes - packet_id * CHUNK_SIZE):
            self.stats.invalid_packets += 1
            self.stats.last_invalid = f"帧 #{frame_id} 分片 {packet_id} 长度不符合位置"
            return
        if source[0] == self.board_ip:
            self.last_valid_packet = time.monotonic()
        if not self.stream_enabled:
            # The board may have rebooted and resumed its default stream.
            # Keep the viewer paused, without flooding the board with stops.
            if self.last_valid_packet >= self._next_stop:
                with self._control_lock:
                    if not self.stream_enabled:
                        self._next_stop = self.last_valid_packet + RETRY_SECONDS
                        self._send(b"0")
            return

        frame = self.frames.get(frame_id)
        if frame is None:
            now = time.monotonic()
            while self._completed and now - self._completed[0][2] > FRAME_TIMEOUT:
                self._completed.popleft()
            if any((peer, fid) == (source, frame_id) for peer, fid, _ in self._completed):
                self.stats.duplicates += 1
                return
            # A burst of distinct IDs must not allocate an unbounded number
            # of packet tables. At 30 fps the entire 2 s window holds 60.
            if len(self.frames) >= MAX_PARTIAL_FRAMES:
                oldest = next(iter(self.frames))
                del self.frames[oldest]
                self.stats.dropped_frames += 1
                self.stats.last_drop = f"帧 #{oldest} 未完成，组帧缓存已满"
            frame = PartialFrame(width, height, source, magic)
            self.frames[frame_id] = frame
        elif (frame.width, frame.height, frame.magic, frame.source) != (width, height, magic, source):
            self.stats.dropped_frames += 1
            self.stats.conflicts += 1
            self.stats.last_drop = f"帧 #{frame_id} 尺寸、格式或来源冲突"
            frame = PartialFrame(width, height, source, magic)
            self.frames[frame_id] = frame

        duplicate = bool(frame.chunks[packet_id])
        if duplicate:
            self.stats.duplicates += 1
        # Copy only the validated payload. The socket buffer is reused on
        # the next read, and a reordered or repeated chunk can land anywhere.
        frame.chunks[packet_id] = bytes(payload[HEADER.size:])
        if not duplicate:
            frame.received += 1
        if frame.received != expected_count:
            return

        raw_bytes = b"".join(frame.chunks)
        del self.frames[frame_id]

        if len(raw_bytes) != frame.total_bytes:
            self.stats.dropped_frames += 1
            self.stats.bad_lengths += 1
            self.stats.last_drop = f"帧 #{frame_id} 整帧字节数异常"
            return

        self._completed.append((source, frame_id, time.monotonic()))
        magic_str = magic.decode("ascii")
        self.stats.frames += 1
        self.stats.last_magic = magic_str
        if self.output.full():
            try:
                self.output.get_nowait()
                self.stats.overwritten += 1
            except queue.Empty:
                pass
        self.output.put_nowait((frame_id, width, height, raw_bytes, source, magic_str))

    @staticmethod
    def _describe_invalid(payload: bytes | memoryview, source: tuple[str, int], reason: str) -> str:
        prefix = payload[:24].hex(" ").upper()
        return (
            f"异常包: {reason} | 来源 {source[0]}:{source[1]} | "
            f"UDP载荷 {len(payload)} 字节 | 前24字节 {prefix}"
        )

    def _expire_frames(self) -> None:
        now = time.monotonic()
        self._next_expire = now + 0.05
        stale = [key for key, frame in self.frames.items() if now - frame.first_seen > FRAME_TIMEOUT]
        for key in stale:
            frame = self.frames.pop(key)
            missing = frame.packet_count - frame.received
            first = frame.chunks.index(b"")
            self.stats.timeouts += 1
            self.stats.missing_packets += missing
            self.stats.last_drop = (
                f"帧 #{key} {frame.width}×{frame.height} {frame.magic.decode()} "
                f"超时缺 {missing}/{frame.packet_count} 片，首缺序号 {first}"
            )
            self.stats.dropped_frames += 1


class ZoomViewer(tk.Tk):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__()
        self.title("OV5640 图传诊断 · 采集目标 1280×720 @ 30 FPS · PC 输出可调")
        self.geometry("1220x800")
        self.minsize(860, 580)
        self.configure(bg="#15181d")

        self.receiver = UdpRgbZoomReceiver(args.bind_ip, args.port, args.board_ip)
        self.rendered_frames = 0
        self._decoded: queue.Queue = queue.Queue(maxsize=1)
        self._closing = threading.Event()
        self._decoder = threading.Thread(target=self._decode_frames, name="video-decode", daemon=True)
        self._next_stats = 0.0
        self.last_image: Image.Image | None = None
        self.photo: ImageTk.PhotoImage | None = None
        self._image_item: int | None = None
        self._next_link_poll = 0.0
        self._link_mbps: int | None = None
        self._next_retry = 0.0
        self._control_enabled = bool(args.port)  # ephemeral loopback tests are passive
        self.last_bytes = 0
        self.last_rate_time = time.monotonic()
        self.rate_mbps = 0.0
        self.last_frames = 0
        self.last_rendered = 0
        self.display_fps = 0.0
        self.rx_fps = 0.0
        self.base_udp_errors = udp_errors()
        self.error_delta = "—"
        self._pending_af_job: str | None = None
        self._loading_ui = False

        self.pc_cfg = ChannelConfig()
        self.hdmi_cfg = ChannelConfig(width=1024, height=768, fmt_rgb565=True)

        self.status = tk.StringVar(value="准备就绪")
        self.stats_text = tk.StringVar(value="等待图像数据…")
        self.link_text = tk.StringVar()
        self.detail_text = tk.StringVar()
        self.drop_text = tk.StringVar()
        self.channel_summary = tk.StringVar()

        self.target_var = tk.StringVar(value=TARGET_OPTIONS[0][0])
        self.fmt_var = tk.StringVar(value="RGB565 (Z565)")
        self.preset_var = tk.StringVar(value=PRESETS[5][0])
        self.width_var = tk.StringVar(value="1280")
        self.height_var = tk.StringVar(value="720")

        self.rot_en_var = tk.BooleanVar(value=True)
        self.angle_var = tk.DoubleVar(value=0.0)
        self.angle_label_var = tk.StringVar(value="0.0°")

        self.zoom_en_var = tk.BooleanVar(value=True)
        self.zoom_var = tk.DoubleVar(value=1.0)
        self.zoom_label_var = tk.StringVar(value="1.00×")

        self._build_ui(args)
        self._refresh_channel_summary()
        self.protocol("WM_DELETE_WINDOW", self.close)
        self._decoder.start()
        self.receiver.start()
        self.after(30, self.poll)

    def _build_ui(self, args: argparse.Namespace) -> None:
        top_bar = ttk.Frame(self, padding=(8, 6))
        top_bar.pack(fill="x")
        ttk.Label(top_bar, text=f"FPGA {args.board_ip} → 本机 {args.bind_ip}:{args.port}").pack(side="left")
        ttk.Button(top_bar, text="截图", command=self.snapshot).pack(side="right", padx=3)
        ttk.Button(top_bar, text="停止UDP", command=self._pause_video).pack(side="right", padx=3)
        ttk.Button(top_bar, text="开始UDP", command=self._start_video).pack(side="right", padx=3)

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
        ttk.Label(bottom, textvariable=self.status).pack(anchor="w")
        ttk.Label(bottom, textvariable=self.link_text).pack(anchor="w")
        ttk.Label(bottom, textvariable=self.stats_text).pack(anchor="w")

        diagnostics = ttk.Frame(self, padding=(10, 1))
        diagnostics.pack(fill="x")
        ttk.Label(diagnostics, textvariable=self.detail_text).pack(anchor="w")
        ttk.Label(diagnostics, textvariable=self.drop_text, foreground="#9c4210").pack(anchor="w")

        summary_bar = ttk.Frame(self, padding=(10, 2))
        summary_bar.pack(fill="x")
        ttk.Label(summary_bar, textvariable=self.channel_summary).pack(side="left")

    def _pause_video(self) -> None:
        self.receiver.send_command(b"0")
        self.status.set("UDP 已暂停")

    def _start_video(self) -> None:
        # Do not take values from the current widgets. They may be editing HDMI.
        pc = self.pc_cfg
        self.receiver.set_affine(1, pc.fmt_rgb565, pc.width, pc.height, pc.angle_deg,
                                 pc.zoom, pc.rot_enabled, pc.zoom_enabled)
        self.receiver.send_command(b"1")
        self._next_retry = time.monotonic() + RETRY_SECONDS

    def _check_link(self, now: float) -> None:
        rx = self.receiver
        if now >= self._next_link_poll:
            self._next_link_poll = now + 3.0
            previous = self._link_mbps
            self._link_mbps = wired_link_mbps(rx.bind_ip)
            if self._link_mbps == 0 and previous != 0 and rx._socket is not None:
                # A removed Windows address may leave an unusable socket
                # open indefinitely, without producing a recvfrom error.
                rx._rebind.set()

        pc = self.pc_cfg
        fmt = "Z565" if pc.fmt_rgb565 else "ZRGB"
        profile = link_profile(self._link_mbps)
        if self._link_mbps == 0:
            link = "本机有线未连接或绑定 IP 不可用"
        elif self._link_mbps is None:
            link = "本机有线速率未知"
        else:
            link = f"本机有线协商 {self._link_mbps} Mb/s"
        if profile:
            budget = f"{fps_budget(profile, pc.width, pc.height, pc.fmt_rgb565):.2f} FPS"
        else:
            budget = " / ".join(
                f"{speed}M {fps_budget(speed, pc.width, pc.height, pc.fmt_rgb565):.2f}"
                for speed in (100, 1000)
            ) + " FPS"
        self.link_text.set(f"{link} | {pc.width}×{pc.height} {fmt} 采集与链路上限 {budget}")
        if not rx.stream_enabled:
            self.status.set("UDP 已暂停")
        elif self._control_enabled and now - rx.last_valid_packet >= RETRY_SECONDS:
            if rx._socket is not None and self._link_mbps != 0 and now >= self._next_retry:
                self._start_video()
            self.status.set("等待 FPGA 有效视频包，连接恢复后自动重试")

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

    def _decode_frames(self) -> None:
        # Overlap Pillow conversion of the next image with presentation of
        # the current one. Keep all Tk calls, including PhotoImage, on the UI
        # thread. Only the raw receive queue may discard a complete frame.
        while not self._closing.is_set():
            try:
                fid, w, h, raw, source, fmt = self.receiver.output.get(timeout=0.1)
            except queue.Empty:
                continue
            image = (rgb565_image(raw, (w, h)) if fmt == "Z565"
                     else Image.frombytes("RGB", (w, h), raw))
            while not self._closing.is_set():
                try:
                    self._decoded.put((fid, image, source, fmt), timeout=0.1)
                    break
                except queue.Full:
                    continue

    def poll(self) -> None:
        # Start the next timer before rendering. Tk dispatches it only after
        # this callback returns, so conversion time counts toward the interval.
        self.after(8 if self._decoded.empty() else 1, self.poll)
        try:
            while True:
                self.status.set(self.receiver.events.get_nowait())
        except queue.Empty:
            pass

        # Draw in order when Tk wakes late. Draining the queue to its final
        # item here would unnecessarily lose frames during short bursts.
        try:
            frame = self._decoded.get_nowait()
        except queue.Empty:
            frame = None

        if frame and self.receiver.stream_enabled:
            frame_id, self.last_image, source, magic_str = frame
            width, height = self.last_image.size
            self.status.set(
                f"画面正常 | {magic_str} | 帧 #{frame_id} | {width}×{height} | 来源 {source[0]}:{source[1]}"
            )
            self._draw()
            self.rendered_frames += 1

        self._update_stats()

    def _draw(self) -> None:
        if not self.last_image:
            self.canvas.delete("all")
            self._image_item = None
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
        image = self.last_image
        scale = min(width / image.width, height / image.height)
        if scale < 1:
            size = max(1, round(image.width * scale)), max(1, round(image.height * scale))
            image = image.resize(size, Image.Resampling.NEAREST)
        if (self.photo is not None and self._image_item is not None and
                (self.photo.width(), self.photo.height()) == image.size):
            self.photo.paste(image)
            self.canvas.coords(self._image_item, width // 2, height // 2)
        else:
            self.photo = ImageTk.PhotoImage(image)
            self.canvas.delete("all")
            self._image_item = self.canvas.create_image(width // 2, height // 2, image=self.photo, anchor="center")

    def _update_stats(self) -> None:
        now = time.monotonic()
        if now < self._next_stats:
            return
        self._next_stats = now + 0.1
        elapsed = now - self.last_rate_time
        stats = self.receiver.stats
        self._check_link(now)
        if elapsed >= 2.0:
            self.rate_mbps = (stats.bytes - self.last_bytes) * 8 / elapsed / 1_000_000
            self.rx_fps = (stats.frames - self.last_frames) / elapsed
            self.display_fps = (self.rendered_frames - self.last_rendered) / elapsed
            self.last_rendered = self.rendered_frames
            self.last_frames = stats.frames
            current = udp_errors()
            if current is not None and self.base_udp_errors is not None:
                self.error_delta = str((current - self.base_udp_errors) & 0xFFFFFFFF)
            self.last_bytes, self.last_rate_time = stats.bytes, now
        self.stats_text.set(
            f"收齐 {self.rx_fps:.2f} FPS | 显示 {self.display_fps:.2f} FPS | {self.rate_mbps:.1f} Mb/s | "
            f"完成 {stats.frames} | 组帧丢失 {stats.dropped_frames} | 显示跳过 {stats.overwritten}"
        )
        self.detail_text.set(
            f"超时 {stats.timeouts} 帧 | 超时缺片 {stats.missing_packets} 个 | 冲突 {stats.conflicts} 帧 | "
            f"长度错误 {stats.bad_lengths} 帧 | 异常包 {stats.invalid_packets} | 重复包 {stats.duplicates} | "
            f"接收缓冲 {stats.rcvbuf / 1048576:.1f} MiB | 全机 IPv4 UDP 接收错误增量 {self.error_delta}"
        )
        self.drop_text.set(stats.last_drop or stats.last_invalid or "尚未记录组帧异常")
        if self.receiver.stream_enabled and stats.invalid_packets and not stats.frames and stats.last_invalid:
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
        self._closing.set()
        self.receiver.stop()
        self._decoder.join(timeout=1.0)
        self.destroy()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="OV5640 FPGA 实时旋转与无级缩放 UDP 上位机")
    parser.add_argument("--board-ip", default="192.168.1.10", help="FPGA IP")
    parser.add_argument("--bind-ip", default="192.168.1.102", help="本机监听 IP")
    parser.add_argument("--port", type=int, default=1234, help="UDP 端口")
    return parser.parse_args()


if __name__ == "__main__":
    ZoomViewer(parse_args()).mainloop()
