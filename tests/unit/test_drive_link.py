"""Host side report parsing and stop semantics. No physical endpoint."""
import binascii
from unittest.mock import MagicMock
import socket
import struct

import pytest

from br_bringup.drive_link import PreviewLink, Status
from br_bringup.wire import SYNC, frame


def reply(seq=1, state=1, bad=0):
    payload = struct.pack('<HBBB11h', seq, state, 1, bad,
                          100, -200, -300, 400, 95, -190, -291, 399, 300, -200, 400)
    data = bytes([27, 0x22]) + payload
    return SYNC + data + struct.pack('<H', binascii.crc_hqx(data, 0xffff))


def client():
    sock = MagicMock(family=socket.AF_INET)
    sock.getpeername.return_value = ('127.0.0.1', 6000)
    return sock


def test_report_fields_and_corruption():
    r = Status.decode(reply(65535, 6, 9))
    assert (r.seq, r.state, r.bad_wheels) == (65535, 'FEEDBACK', ('FL', 'RR'))
    assert r.target_rpm == (100, -200, -300, 400)
    assert r.measured_rpm == (95, -190, -291, 399)
    assert r.twist == (.3, -.2, .4)
    for i in range(33):
        data = bytearray(reply())
        data[i] ^= 1
        with pytest.raises(ValueError):
            Status.decode(data)
    with pytest.raises(ValueError):
        Status.decode(reply(state=250))


def test_no_remote_or_unarmed_start():
    sock = client()
    sock.getpeername.return_value = ('192.0.2.1', 1234)
    with pytest.raises(ValueError):
        PreviewLink(sock)
    sock = client()
    with pytest.raises(RuntimeError):
        PreviewLink(sock).exchange(.1)
    sock.sendall.assert_not_called()


def test_split_and_nan():
    sock = client()
    sock.recv.side_effect = [reply()[:2], reply()[2:], reply(2, 2), reply(3)]
    link = PreviewLink(sock)
    assert link.exchange().state == 'READY'
    assert link.exchange(-.2, .36, .18).state == 'RUNNING'
    sock.sendall.assert_called_with(frame(2, -.2, .36, .18, enabled=True))
    with pytest.raises(ValueError):
        link.exchange(float('nan'))
    sock.sendall.assert_called_with(frame(3))


@pytest.mark.parametrize('value', [b'', reply(2), TimeoutError(), bytes(33)])
def test_link_errors_close_session(value):
    sock = client()
    sock.recv.side_effect = [value]
    link = PreviewLink(sock)
    with pytest.raises((ValueError, OSError)):
        link.exchange()
    assert not link.ready
    sock.close.assert_called_once()
