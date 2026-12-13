"""Local Windows Ethernet speed and the FPGA's UDP pacing budget."""

from __future__ import annotations

import ctypes as ct
import socket
import sys

from receive_rgb_udp import CHUNK_SIZE

# The packetizer uses 1522 GMII byte periods on the wire and 144 extra
# idle periods for a full packet. At 100 Mb/s each byte takes 80 ns.
PACKET_PERIOD = 1666
CAPTURE_FPS = 30.0


def fps_budget(link_mbps: int, width: int, height: int, rgb565: bool) -> float:
    """Upper limit from capture and packet pacing, before rendering or losses."""
    size = width * height * (2 if rgb565 else 3)
    count = (size + CHUNK_SIZE - 1) // CHUNK_SIZE
    # Short final packets still pay the IP/MAC/IFG, header and throttle cost.
    tail = size - (count - 1) * CHUNK_SIZE
    periods = size + count * (PACKET_PERIOD - CHUNK_SIZE) + max(0, 2 - tail)
    return min(CAPTURE_FPS, link_mbps * 125_000 / periods)


def link_profile(speed: int | None) -> int | None:
    """Limit the PC's local link speed to the FPGA's two operating modes."""
    if speed and speed >= 1000:
        return 1000
    return 100 if speed == 100 else None


# Prefixes of Windows IP_ADAPTER_ADDRESSES_LH and
# IP_ADAPTER_UNICAST_ADDRESS_LH, through the last field we inspect.
class _Unicast(ct.Structure):
    pass


_Unicast._fields_ = [
    ("alignment", ct.c_uint64), ("next", ct.POINTER(_Unicast)),
    ("sockaddr", ct.c_void_p), ("addr_len", ct.c_int),
]


class _Adapter(ct.Structure):
    pass


_Adapter._fields_ = [
    ("length", ct.c_uint32), ("index", ct.c_uint32),
    ("next", ct.POINTER(_Adapter)), ("name", ct.c_void_p),
    ("unicast", ct.POINTER(_Unicast)),
    ("other_addresses_and_names", ct.c_void_p * 6),
    ("mac", ct.c_ubyte * 8), ("mac_length", ct.c_uint32),
    ("flags", ct.c_uint32), ("mtu", ct.c_uint32),
    ("if_type", ct.c_uint32), ("oper_status", ct.c_uint32),
    ("ipv6_index", ct.c_uint32), ("zone_indices", ct.c_uint32 * 16),
    ("first_prefix", ct.c_void_p),
    ("tx_bps", ct.c_uint64), ("rx_bps", ct.c_uint64),
]


def _find_wired(adapter, ipv4: bytes) -> int | None:
    while adapter:
        item = adapter.contents
        address = item.unicast
        while address:
            row = address.contents
            # sockaddr_in begins with a 16-bit family, a port and IPv4 bytes.
            if row.sockaddr and row.addr_len >= 8 and ct.string_at(row.sockaddr + 4, 4) == ipv4:
                if item.if_type != 6 or item.length < ct.sizeof(_Adapter):  # IF_TYPE_ETHERNET_CSMACD
                    return None
                if item.oper_status != 1:  # IfOperStatusUp
                    return 0
                if 0 < item.rx_bps < (1 << 64) - 1:
                    return round(item.rx_bps / 1_000_000)
                return None
            address = row.next
        adapter = item.next
    return 0  # explicit bind address disappeared, e.g. when a cable was removed


def wired_link_mbps(bind_ip: str) -> int | None:
    """Return speed, 0 for disconnected/unassigned, or None if unknown.

    This reads local adapter state only. A switch can have a slower FPGA
    port than the PC port, so the board test also accepts an override.
    """
    if sys.platform != "win32" or bind_ip == "0.0.0.0" or bind_ip.startswith("127."):
        return None
    try:
        ip = socket.inet_pton(socket.AF_INET, bind_ip)
        api = ct.windll.iphlpapi.GetAdaptersAddresses
        size = ct.c_uint32(15 * 1024)
        for _ in range(3):
            buf = ct.create_string_buffer(size.value)
            # IPv4 only. Skip anycast, multicast and DNS information.
            rc = api(socket.AF_INET, 0x000E, None, buf, ct.byref(size))
            if rc == 0:
                return _find_wired(ct.cast(buf, ct.POINTER(_Adapter)), ip)
            if rc != 111:  # ERROR_BUFFER_OVERFLOW supplies a new size
                break
    except (OSError, AttributeError, ValueError):
        pass
    return None
