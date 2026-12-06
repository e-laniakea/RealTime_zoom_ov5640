"""Localhost integration: real Tk viewer, sockets and simulator packet capture."""
import argparse
from pathlib import Path
import socket
import time

from check_host import reference
from ov5640_zoom_viewer import HEADER, ZoomViewer


def main():
    packets = [bytes.fromhex(row) for row in Path('packets.hex').read_text().splitlines()]
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as board:
        board.bind(('127.0.0.2', 0))
        board.settimeout(3)
        port = board.getsockname()[1]
        viewer = ZoomViewer(argparse.Namespace(bind_ip='127.0.0.1', board_ip='127.0.0.2', port=port))
        try:
            if board.recv(64) != b'1':
                raise ValueError('Missing start command')
            for fid, (w, h) in enumerate(((96, 72), (32, 24), (64, 48)), 1):
                viewer.width_var.set(str(w))
                viewer.height_var.set(str(h))
                viewer._apply_custom_zoom()
                if board.recv(64) != b'SZ' + w.to_bytes(2, 'big') + h.to_bytes(2, 'big'):
                    raise ValueError('Wrong GUI zoom command')
                for packet in reversed(packets):
                    if HEADER.unpack_from(packet)[1] == fid:
                        board.sendto(packet, ('127.0.0.1', port))
                deadline = time.monotonic() + 3
                while viewer.last_image is None or viewer.last_image.size != (w, h):
                    if time.monotonic() >= deadline:
                        raise TimeoutError(f'Viewer did not render frame {fid}')
                    viewer.update()
                    time.sleep(.005)
                if viewer.photo is None or viewer.last_image.tobytes() != reference(w, h):
                    raise ValueError('Rendered source image mismatch')
                print(f'Loopback GUI displayed frame {fid}: {w}x{h}')
        finally:
            viewer.close()
        if board.recv(64) != b'0':
            raise ValueError('Missing stop command')


if __name__ == '__main__':
    main()