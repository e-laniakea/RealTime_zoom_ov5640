"""Offline dual-speed and reconnect checks. No packets leave this process."""

import contextlib
import ctypes as ct
import io
import socket
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import check_board_720p as board
import link_speed
import ov5640_zoom_viewer as viewer
from receive_rgb_udp import AF_CMD, HEADER


def receiver():
    return viewer.UdpRgbZoomReceiver("127.0.0.1", 1234, "127.0.0.1")


class LinkTest(unittest.TestCase):
    def test_windows_adapter_selection(self):
        ip = socket.inet_aton("192.0.2.5")
        raw = ct.create_string_buffer(b"\x02\0\0\0" + ip + bytes(8))
        addr = link_speed._Unicast(sockaddr=ct.addressof(raw), addr_len=16)
        nic = link_speed._Adapter(length=ct.sizeof(link_speed._Adapter), if_type=6,
                                  oper_status=1, unicast=ct.pointer(addr))
        first = link_speed._Adapter(next=ct.pointer(nic))
        for speed in (100, 1000, 2500):
            nic.rx_bps = speed*1_000_000
            self.assertEqual(link_speed._find_wired(ct.pointer(first), ip), speed)
        self.assertEqual(link_speed._find_wired(ct.pointer(first), bytes(4)), 0)
        nic.oper_status = 2
        self.assertEqual(link_speed._find_wired(ct.pointer(first), ip), 0)
        nic.if_type = 71  # Wi-Fi
        self.assertIsNone(link_speed._find_wired(ct.pointer(first), ip))
        self.assertIsNone(link_speed.wired_link_mbps("127.0.0.1"))
        with patch.object(board, "wired_link_mbps", return_value=100), contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(board.choose_link("192.0.2.5", None), 100)
            self.assertEqual(board.choose_link("192.0.2.5", 1000), 1000)

    def test_budgets_and_acceptance(self):
        for mbps, fmt, fps in [(100, "Z565", 5.86172), (100, "ZRGB", 3.90781),
                                (1000, "Z565", 30), (1000, "ZRGB", 30)]:
            self.assertAlmostEqual(link_speed.fps_budget(mbps, 1280, 720, fmt == "Z565"), fps, places=4)
            self.assertTrue(self.simulate(mbps, fmt, fps))
        self.assertFalse(self.simulate(1000, "Z565", 5.86172))
        self.assertFalse(self.simulate(100, "ZRGB", 3.90781, loss=True))

    def simulate(self, mbps, fmt, fps, loss=False):
        rx = receiver()
        clock = SimpleNamespace(now=100.0, fid=0xFFFFFFF8)

        def next_frame(timeout):
            clock.now += 1 / fps
            clock.fid = (clock.fid + 1) & 0xFFFFFFFF
            if loss and clock.fid == 0:
                rx.stats.missing_packets += 1
                rx.stats.dropped_frames += 1
                clock.fid += 1
            return clock.fid, 1280, 720, b"", (rx.board_ip, 1234), fmt

        rx.output.get = next_frame
        with patch.object(board, "time", SimpleNamespace(monotonic=lambda: clock.now)), \
             patch.object(board, "udp_errors", return_value=None), contextlib.redirect_stdout(io.StringIO()):
            return board.measure(rx, fmt, 2, mbps)

    def test_pause_reconnect_and_pc_only(self):
        rx = receiver()
        rx._socket = sock = Mock()
        now = viewer.time.monotonic()
        gui = SimpleNamespace(receiver=rx, pc_cfg=viewer.ChannelConfig(fmt_rgb565=False, angle_deg=45),
                              _next_link_poll=0, _link_mbps=None, _control_enabled=True,
                              _next_retry=0, status=Mock(), link_text=Mock())
        gui._start_video = lambda: viewer.ZoomViewer._start_video(gui)
        with patch.object(viewer, "wired_link_mbps", return_value=100) as query:
            viewer.ZoomViewer._check_link(gui, now)
            self.assertIn("3.91 FPS", gui.link_text.set.call_args.args[0])
            rx.last_valid_packet = now - 3.0
            rx._accept(b"bad", (rx.board_ip, 1234))
            viewer.ZoomViewer._check_link(gui, now)
            viewer.ZoomViewer._check_link(gui, now + 0.2)
            self.assertEqual(query.call_count, 1)
            commands = [call.args[0] for call in sock.sendto.call_args_list]
            self.assertEqual(len(commands), 2)
            self.assertEqual(AF_CMD.unpack(commands[0])[:5], (b"AF", 1, 0, 1280, 720))
            self.assertEqual(commands[1], b"1")
            viewer.ZoomViewer._pause_video(gui)
            viewer.ZoomViewer._check_link(gui, now + 10)
            self.assertEqual(sock.sendto.call_count, 3)
            self.assertEqual(sock.sendto.call_args.args[0], b"0")
            rx._next_stop = 0
            rx._accept(HEADER.pack(b"Z565", 1, 32, 24, 0, 1440)+bytes(1440), (rx.board_ip, 1234))
            self.assertFalse(rx.stream_enabled)
            self.assertEqual(sock.sendto.call_args.args[0], b"0")
            self.assertFalse(rx.frames)

    def test_bind_retry_while_paused(self):
        rx = receiver()
        rx.send_command(b"0")
        rx._configure_socket = Mock(side_effect=[OSError("address unavailable"), None])
        rx._receive = Mock(side_effect=lambda sock: rx._stop.set())
        with patch.object(rx._stop, "wait"), patch.object(viewer.socket, "socket") as factory:
            rx._run()
        self.assertEqual(rx._configure_socket.call_count, 2)
        factory.return_value.__enter__.return_value.sendto.assert_not_called()
        self.assertFalse(rx.stream_enabled)


if __name__ == "__main__":
    unittest.main()
