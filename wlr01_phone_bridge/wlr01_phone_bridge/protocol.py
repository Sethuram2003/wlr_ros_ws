"""The wire format between the phone app (ios/Runner/RosBridge.swift) and this node.

Every message, both ways, is one frame:

    u32 big-endian header length | u32 big-endian blob length | header (UTF-8 JSON object) | blob (raw bytes)

The header's "t" says what the message is; the blob carries images, depth, audio (or is empty).
"""

from __future__ import annotations

import json
import math
import struct
from typing import Any, Iterator

PROTOCOL_VERSION = 1
DEFAULT_PORT = 5678
SERVICE_TYPE = '_wlr01._tcp.local.'

MAX_HEADER = 1 << 20  # 1 MiB
MAX_BLOB = 64 << 20  # 64 MiB

_LENGTHS = struct.Struct('>II')


class ProtocolError(Exception):
    """The other side sent something that is not a valid frame."""


def _finite(value: Any) -> Any:
    """JSON has no NaN or infinity: they become null."""
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if isinstance(value, dict):
        return {k: _finite(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_finite(v) for v in value]
    return value


def encode(header: dict, blob: bytes = b'') -> bytes:
    """One frame."""
    h = json.dumps(_finite(header), separators=(',', ':'), allow_nan=False).encode('utf-8')
    if len(h) > MAX_HEADER:
        raise ProtocolError(f'header too long ({len(h)} bytes)')
    if len(blob) > MAX_BLOB:
        raise ProtocolError(f'blob too long ({len(blob)} bytes)')
    return _LENGTHS.pack(len(h), len(blob)) + h + bytes(blob)


class FrameReader:
    """Collects bytes as they arrive and yields complete (header, blob) frames."""

    def __init__(self) -> None:
        self._buf = bytearray()

    def feed(self, data: bytes) -> Iterator[tuple[dict, bytes]]:
        self._buf += data
        while True:
            if len(self._buf) < 8:
                return
            header_len, blob_len = _LENGTHS.unpack_from(self._buf, 0)
            if header_len == 0 or header_len > MAX_HEADER or blob_len > MAX_BLOB:
                raise ProtocolError(f'bad frame lengths {header_len} / {blob_len}')
            end = 8 + header_len + blob_len
            if len(self._buf) < end:
                return
            raw = bytes(self._buf[8:8 + header_len])
            blob = bytes(self._buf[8 + header_len:end])
            del self._buf[:end]
            try:
                header = json.loads(raw.decode('utf-8'))
            except (UnicodeDecodeError, json.JSONDecodeError) as e:
                raise ProtocolError(f'header is not JSON: {e}') from e
            if not isinstance(header, dict):
                raise ProtocolError('header is not a JSON object')
            yield header, blob

    @property
    def pending(self) -> int:
        """Bytes received but not yet part of a whole frame."""
        return len(self._buf)


class ClockSync:
    """Phone sensor time (seconds since the phone booted) to this computer's clock.

    The node sends "ping" with its send time; the phone answers "pong" with its own time. The sample with the
    shortest round trip among the recent ones gives the best offset (half the round trip is the uncertainty).
    """

    def __init__(self, window: int = 20) -> None:
        self._window = window
        self._samples: list[tuple[float, float]] = []  # (round trip, offset)

    def add(self, host_sent: float, phone: float, host_received: float) -> None:
        rtt = host_received - host_sent
        if rtt < 0:
            return
        offset = host_sent + rtt / 2 - phone
        self._samples.append((rtt, offset))
        del self._samples[:-self._window]

    @property
    def synced(self) -> bool:
        return bool(self._samples)

    @property
    def offset(self) -> float | None:
        if not self._samples:
            return None
        return min(self._samples)[1]

    @property
    def round_trip(self) -> float | None:
        if not self._samples:
            return None
        return min(self._samples)[0]

    def to_host(self, phone_time: float, fallback: float) -> float:
        """Host time of a phone timestamp; `fallback` (e.g. the receive time) until synced."""
        offset = self.offset
        if offset is None or phone_time is None:
            return fallback
        return phone_time + offset
