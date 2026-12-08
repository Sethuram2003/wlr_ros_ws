import os
import plistlib
import socket
import struct
import tempfile
import threading

import pytest

from wlr01_phone_bridge import usbmux


class FakeUsbmuxd:
    """Answers ListDevices and Connect like usbmuxd, then echoes bytes as the phone would."""

    def __init__(self, refuse: bool = False) -> None:
        self.dir = tempfile.mkdtemp()
        self.path = os.path.join(self.dir, 'usbmuxd')
        self.refuse = refuse
        self.requests = []
        self.server = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
        self.server.bind(self.path)
        self.server.listen()
        threading.Thread(target=self._serve, daemon=True).start()

    def _serve(self) -> None:
        while True:
            try:
                conn, _ = self.server.accept()
            except OSError:
                return
            threading.Thread(target=self._client, args=(conn,), daemon=True).start()

    def _client(self, conn) -> None:
        with conn:
            head = conn.recv(16, socket.MSG_WAITALL)
            length, version, kind, tag = struct.unpack('<IIII', head)
            req = plistlib.loads(conn.recv(length - 16, socket.MSG_WAITALL))
            self.requests.append((version, kind, req))
            if req['MessageType'] == 'ListDevices':
                reply = {'DeviceList': [
                    {'DeviceID': 3, 'MessageType': 'Attached',
                     'Properties': {'ConnectionType': 'Network', 'DeviceID': 3, 'SerialNumber': 'wifi-sync'}},
                    {'DeviceID': 7, 'MessageType': 'Attached',
                     'Properties': {'ConnectionType': 'USB', 'DeviceID': 7, 'SerialNumber': '00008130-ABC'}},
                ]}
            else:
                reply = {'MessageType': 'Result', 'Number': 3 if self.refuse else 0}
            body = plistlib.dumps(reply)
            conn.sendall(struct.pack('<IIII', 16 + len(body), 1, 8, tag) + body)
            if req['MessageType'] == 'Connect' and not self.refuse:
                data = conn.recv(100)
                conn.sendall(b'echo:' + data)

    def close(self) -> None:
        self.server.close()


@pytest.fixture
def mux():
    m = FakeUsbmuxd()
    yield m
    m.close()


def test_lists_only_usb_phones(mux):
    assert usbmux.list_devices(mux.path) == [{'id': 7, 'serial': '00008130-ABC'}]
    version, kind, req = mux.requests[0]
    assert (version, kind) == (1, 8)


def test_connect_gives_a_tunnel_to_the_port(mux):
    sock = usbmux.connect(7, 5678, mux.path)
    sock.sendall(b'hi')
    assert sock.recv(100) == b'echo:hi'
    sock.close()
    req = mux.requests[-1][2]
    assert req['DeviceID'] == 7
    assert req['PortNumber'] == 0x2E16  # 5678 = 0x162E, byte-swapped


def test_refused_and_missing_daemon_are_explained():
    m = FakeUsbmuxd(refuse=True)
    try:
        with pytest.raises(usbmux.UsbmuxError, match='app open'):
            usbmux.connect(7, 5678, m.path)
    finally:
        m.close()
    with pytest.raises(usbmux.UsbmuxError, match='not running'):
        usbmux.list_devices('/nonexistent/usbmuxd')
