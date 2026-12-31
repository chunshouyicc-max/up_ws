"""Linux PTY bench. No physical serial device or motor."""
import binascii
import os
import select
import struct
import threading
import time

from .uart import Session, open_port
from .wire import Receiver, frame


def reply(seq, state, bad=0):
    body = bytes([27, 34]) + struct.pack('<HBBB11h', seq, state, 0, bad, *([0]*11))
    return b'\xa5\x5a' + body + struct.pack('<H', binascii.crc_hqx(body, 65535))


def self_test():
    master, slave = os.openpty()
    done = threading.Event()
    rx = Receiver()
    observed = []
    def board():
        while not done.is_set():
            if not select.select([master], [], [], .01)[0]:
                continue
            chunk = os.read(master, 256)
            before = rx.seq
            for byte in chunk:
                rx.feed(bytes([byte]), time.monotonic())
            if before == rx.seq:
                continue
            v = rx.current(time.monotonic())
            observed.append(v)
            ack = reply(rx.seq, 2 if any(v) else 1)
            body = struct.pack('<BBH4B', 6, 35, rx.seq, 1, 2, 1, 0)
            ext = b'\xa5\x5a' + body + struct.pack('<H', binascii.crc_hqx(body, 65535))
            os.write(master, ext + b'noise' + reply(rx.seq, 6)[:-1] + b'\xff' +
                     reply((rx.seq-1) & 65535, 6) + ack[:7])
            time.sleep(.001)
            os.write(master, ack[7:])

    thread = threading.Thread(target=board)
    try:
        with open_port(os.ttyname(slave)) as port:
            thread.start()
            link = Session(port, True)
            link.seq = 65534
            link.update((1., 0., 0.))
            assert link.cycle().state == 'READY'
            assert link.mechanism == dict(lift=1, claw=2, climb=1, faults=0)
            link.update((.25, -.1, .2))
            assert link.cycle().seq == 0 and observed[-1] == (250, -100, 200)
            link.update((2.4, -.8, 2.))
            link.cycle()
            assert observed[-1] == (1200, -400, 1000)
            time.sleep(.11)
            link.cycle()
            assert observed[-1] == (0, 0, 0) and link.error
            link.update((1., 0., 0.))
            link.cycle()
            assert not any(observed[-1])
            done.set()
            thread.join()
            try:
                link.cycle()
            except TimeoutError:
                pass
            else:
                raise AssertionError('missing timeout')
    finally:
        done.set()
        if thread.ident is not None:
            thread.join()
        os.close(slave)
        os.close(master)
    rx = Receiver()
    rx.feed(frame(1, .1, enabled=True), 0.)
    rx.feed(frame(1, .3, enabled=True), .14)
    assert rx.current(.149) == (100, 0, 0) and rx.current(.150) == (0, 0, 0)
    print('PASS USART2 PTY 双向、CRC、分帧、旧应答、序号回绕、限速、断流锁停、超时')
