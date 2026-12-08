import json
import math
import struct

import pytest

from wlr01_phone_bridge.protocol import ClockSync, FrameReader, ProtocolError, encode


def test_frame_layout_matches_the_app():
    frame = encode({'t': 'ping', 'id': 7}, b'\x01\x02')
    header_len, blob_len = struct.unpack('>II', frame[:8])
    assert blob_len == 2
    assert json.loads(frame[8:8 + header_len]) == {'t': 'ping', 'id': 7}
    assert frame[8 + header_len:] == b'\x01\x02'


def test_reader_handles_frames_split_and_joined_anyhow():
    frames = [({'t': 'imu', 'i': i}, bytes([i]) * i) for i in range(5)]
    data = b''.join(encode(h, b) for h, b in frames)
    for chunk in (1, 3, 7, len(data)):
        reader = FrameReader()
        out = []
        for i in range(0, len(data), chunk):
            out.extend(reader.feed(data[i:i + chunk]))
        assert out == frames
        assert reader.pending == 0


def test_nan_and_infinity_become_null():
    frame = encode({'t': 'fix', 'speed': math.nan, 'v': [1.0, math.inf]})
    (header, _), = FrameReader().feed(frame)
    assert header == {'t': 'fix', 'speed': None, 'v': [1.0, None]}


def test_bad_frames_are_rejected():
    with pytest.raises(ProtocolError):
        list(FrameReader().feed(struct.pack('>II', 0, 0)))
    with pytest.raises(ProtocolError):
        list(FrameReader().feed(struct.pack('>II', 2 << 20, 0)))
    with pytest.raises(ProtocolError):
        list(FrameReader().feed(struct.pack('>II', 3, 0) + b'[1]'))
    with pytest.raises(ProtocolError):
        list(FrameReader().feed(struct.pack('>II', 3, 0) + b'{x}'))


def test_clock_sync_uses_the_shortest_round_trip():
    c = ClockSync(window=5)
    assert c.to_host(10.0, fallback=99.0) == 99.0
    # phone clock = host clock - 1000; round trips of 40 ms (asymmetric) and 2 ms
    c.add(host_sent=1000.0, phone=0.030, host_received=1000.040)
    c.add(host_sent=1001.0, phone=1.001, host_received=1001.002)
    assert c.round_trip == pytest.approx(0.002)
    assert c.offset == pytest.approx(1000.0, abs=1e-9)
    assert c.to_host(5.0, fallback=0.0) == pytest.approx(1005.0)
    c.add(2000.0, 0.0, 1999.0)  # negative round trip: ignored
    assert c.round_trip == pytest.approx(0.002)
