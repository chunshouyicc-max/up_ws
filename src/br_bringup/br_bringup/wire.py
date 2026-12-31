"""BR little-endian velocity command and reference decoder."""
import binascii
import math
import struct

SYNC = b'\xa5\x5a'
TYPE = 0x21
PAYLOAD = struct.Struct('<HhhhBH')
SIZE = PAYLOAD.size + 6
TTL_MS = 150


def frame(sequence, vx=0., vy=0., wz=0., *, enabled=False):
    values = (vx, vy, wz)
    if not all(math.isfinite(v) and abs(v) <= 32.767 for v in values):
        raise ValueError('Non-finite or unrepresentable command')
    speeds = [round(1000*v) if enabled else 0 for v in values]
    payload = PAYLOAD.pack(sequence & 65535,*speeds,int(enabled),TTL_MS)
    body = bytes((PAYLOAD.size,TYPE)) + payload
    return SYNC + body + struct.pack('<H',binascii.crc_hqx(body,0xffff))


class Receiver:
    """Reference parser for stream boundaries, freshness and disconnection."""
    def __init__(self):
        self.buffer = bytearray()
        self.seq = None
        self.until = 0.
        self.command = (0,0,0)

    def feed(self, data, now):
        if not data:
            self.__init__()
            return
        self.buffer.extend(data)
        while len(self.buffer) >= 2:
            if not self.buffer.startswith(SYNC):
                del self.buffer[0]
                continue
            if len(self.buffer) < SIZE:
                break
            part = self.buffer[:SIZE]
            if (part[2:4] != bytes((PAYLOAD.size,TYPE)) or
                    binascii.crc_hqx(part[2:-2],0xffff) != int.from_bytes(part[-2:],'little')):
                del self.buffer[0]
                self.until = 0.
                continue
            del self.buffer[:SIZE]
            seq,x,y,w,enable,ttl = PAYLOAD.unpack(part[4:-2])
            if self.seq is not None and not 0 < (seq-self.seq) % 65536 < 32768:
                continue
            self.seq = seq
            self.command = (x,y,w)
            self.until = now + ttl/1000 if enable==1 and 0<ttl<=TTL_MS else 0.

    def current(self, now):
        return self.command if now<self.until else (0,0,0)


def main():
    from .uart_test import self_test
    self_test()


if __name__ == '__main__':
    main()
