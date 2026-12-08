"""A TCP connection to the phone over the USB cable, through Apple's usbmuxd.

usbmuxd runs on macOS (built in) and on Linux (package `usbmuxd`; pair once with `idevicepair pair`). It listens
on /var/run/usbmuxd; asked to "Connect" to a port on a device, the same socket becomes a plain byte tunnel to that
port on the phone.
"""

from __future__ import annotations

import plistlib
import socket
import struct

SOCKET_PATH = '/var/run/usbmuxd'
_HEADER = struct.Struct('<IIII')  # length (with header), version, message type, tag
_VERSION = 1
_PLIST = 8


class UsbmuxError(Exception):
    pass


def _request(sock: socket.socket, payload: dict, tag: int) -> dict:
    body = plistlib.dumps({
        'ClientVersionString': 'wlr01_phone_bridge',
        'ProgName': 'wlr01_phone_bridge',
        'kLibUSBMuxVersion': 3,
        **payload,
    })
    sock.sendall(_HEADER.pack(_HEADER.size + len(body), _VERSION, _PLIST, tag) + body)
    head = _recv_exact(sock, _HEADER.size)
    length, _, _, _ = _HEADER.unpack(head)
    if length < _HEADER.size or length > 16 << 20:
        raise UsbmuxError(f'bad usbmuxd reply length {length}')
    return plistlib.loads(_recv_exact(sock, length - _HEADER.size))


def _recv_exact(sock: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise UsbmuxError('usbmuxd closed the connection')
        buf += chunk
    return bytes(buf)


def _open(path: str, timeout: float) -> socket.socket:
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    sock.settimeout(timeout)
    try:
        sock.connect(path)
    except OSError as e:
        sock.close()
        raise UsbmuxError(f'usbmuxd is not running ({path}: {e.strerror}). On Linux: sudo apt install usbmuxd') from e
    return sock


def list_devices(path: str = SOCKET_PATH, timeout: float = 2.0) -> list[dict]:
    """Phones attached by USB: [{'id': DeviceID, 'serial': UDID}]."""
    sock = _open(path, timeout)
    try:
        reply = _request(sock, {'MessageType': 'ListDevices'}, tag=1)
    finally:
        sock.close()
    out = []
    for d in reply.get('DeviceList', []):
        props = d.get('Properties', {})
        if props.get('ConnectionType', 'USB') != 'USB':
            continue  # Wi-Fi sync entries
        out.append({'id': d.get('DeviceID', props.get('DeviceID')), 'serial': props.get('SerialNumber', '')})
    return out


def connect(device_id: int, port: int, path: str = SOCKET_PATH, timeout: float = 5.0) -> socket.socket:
    """A socket connected to `port` on the phone."""
    sock = _open(path, timeout)
    try:
        swapped = ((port & 0xFF) << 8) | (port >> 8)  # usbmuxd wants the port in network byte order
        reply = _request(sock, {'MessageType': 'Connect', 'DeviceID': device_id, 'PortNumber': swapped}, tag=2)
        number = reply.get('Number', -1)
        if number != 0:
            reasons = {2: 'device not found', 3: 'connection refused (is the WLR-01 app open on the phone?)',
                       6: 'bad version'}
            raise UsbmuxError(f'usbmuxd could not connect to port {port}: {reasons.get(number, number)}')
    except Exception:
        sock.close()
        raise
    sock.settimeout(None)
    return sock
