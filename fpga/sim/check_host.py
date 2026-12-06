"""Replay the simulated UDP payloads through the viewer and check every channel."""
from pathlib import Path
import sys
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'host'))
from ov5640_zoom_viewer import UdpRgbZoomReceiver


def camera(x, y):
    r, g, b = x * 31 // 63, y * 63 // 47, (x + y) * 31 // 110
    return r << 3 | r >> 2, g << 2 | g >> 4, b << 3 | b >> 2


def reference(w, h):
    rgb = bytearray()
    for y in range(h):
        iy, fy = divmod(y * (47 * 256 // (h - 1)), 256)
        for x in range(w):
            ix, fx = divmod(x * (63 * 256 // (w - 1)), 256)
            sums = [32768] * 3
            for dx, wx in enumerate((256 - fx, fx)):
                for dy, wy in enumerate((256 - fy, fy)):
                    pixel = camera(min(ix + dx, 63), min(iy + dy, 47))
                    for c in range(3):
                        sums[c] += wx * wy * pixel[c]
            rgb.extend(v >> 16 for v in sums)
    return rgb


def main():
    host = UdpRgbZoomReceiver('127.0.0.1', 1234, '127.0.0.1')
    if sys.argv[1:] == ['commands']:
        host._socket = Mock()
        host.set_zoom_resolution(32, 24)
        host.send_command(b'0')
        host.set_zoom_resolution(64, 48)
        host.send_command(b'1')
        data = b''.join(call.args[0] for call in host._socket.sendto.call_args_list)
        Path('commands.hex').write_text(data.hex(' '), encoding='ascii')
        return
    sizes = [(96, 72), (32, 24), (64, 48)]
    count = 0
    for line in Path('packets.hex').read_text(encoding='ascii').splitlines():
        host._accept(bytes.fromhex(line), ('127.0.0.1', 1234))
        if not host.output.empty():
            fid, w, h, data, _ = host.output.get_nowait()
            if fid != count + 1 or (w, h) != sizes[count]:
                raise ValueError(f'Unexpected frame {fid}: {w}x{h}')
            expected = reference(w, h)
            if data != expected:
                i = next(i for i, v in enumerate(data) if v != expected[i])
                raise ValueError(f'Frame {fid} byte {i}: got {data[i]}, expected {expected[i]}')
            print(f'Frame {fid}: {w}x{h}, {len(data)} RGB bytes correct')
            count += 1
    if count != 3 or host.stats.invalid_packets or host.stats.dropped_frames or host.frames:
        raise ValueError(f'Incomplete or invalid replay: {host.stats}')


if __name__ == '__main__':
    main()