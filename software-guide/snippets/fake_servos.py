"""fake_servos.py - pretend servos, so you can test your driver with no hardware.

It behaves like a serial port: you write request bytes, it queues replies.
"""
from feetech_bus import (checksum, PING, READ, WRITE, SYNC_READ, SYNC_WRITE,
                         BROADCAST_ID, ADDR_GOAL_POSITION, ADDR_PRESENT_POSITION)


class FakeServoPort:
    def __init__(self, ids=(1, 2, 3)):
        self.mem = {}
        for sid in ids:
            m = bytearray(80)
            m[5] = sid                      # ID register
            m[42], m[43] = 0x00, 0x08       # goal position 2048
            m[56], m[57] = 0x00, 0x08       # present position 2048
            m[62], m[63] = 60, 25           # 6.0 V, 25 C
            self.mem[sid] = m
        self.rx = bytearray()
        self.log = []                       # every packet we were sent

    # pyserial-like interface
    def reset_input_buffer(self):
        self.rx.clear()

    def read(self, n):
        out, self.rx = bytes(self.rx[:n]), self.rx[n:]
        return out

    def write(self, data):
        data = bytes(data)
        self.log.append(data)
        assert data[:2] == b"\xff\xff", "missing header"
        sid, length, instr = data[2], data[3], data[4]
        params = data[5:5 + length - 2]
        assert checksum(data[2:-1]) == data[-1], "bad checksum in request"
        if instr == PING and sid in self.mem:
            self._reply(sid, b"")
        elif instr == READ and sid in self.mem:
            addr, n = params
            self._reply(sid, bytes(self.mem[sid][addr:addr + n]))
        elif instr == WRITE:
            addr, payload = params[0], params[1:]
            targets = self.mem.values() if sid == BROADCAST_ID else [self.mem.get(sid)]
            for m in targets:
                if m is not None:
                    m[addr:addr + len(payload)] = payload
                    if addr <= ADDR_GOAL_POSITION < addr + len(payload):
                        self._settle(m)
            if sid != BROADCAST_ID and sid in self.mem:
                self._reply(sid, b"")
        elif instr == SYNC_WRITE:
            addr, n = params[0], params[1]
            body = params[2:]
            for i in range(0, len(body), n + 1):
                m = self.mem.get(body[i])
                if m is not None:
                    m[addr:addr + n] = body[i + 1:i + 1 + n]
                    if addr <= ADDR_GOAL_POSITION < addr + n:
                        self._settle(m)
        elif instr == SYNC_READ:
            addr, n, ids = params[0], params[1], params[2:]
            for i in ids:
                if i in self.mem:
                    self._reply(i, bytes(self.mem[i][addr:addr + n]))

    def _settle(self, m):
        # Teleport: present position jumps straight to the goal.
        g = ADDR_GOAL_POSITION
        p = ADDR_PRESENT_POSITION
        m[p:p + 2] = m[g:g + 2]

    def _reply(self, sid, params, error=0):
        body = bytes([sid, len(params) + 2, error]) + params
        self.rx += b"\xff\xff" + body + bytes([checksum(body)])


if __name__ == "__main__":
    from feetech_bus import FeetechBus
    bus = FeetechBus(None, ser=FakeServoPort(ids=(1, 2, 3)))
    print("ping 1:", bus.ping(1), " ping 9:", bus.ping(9))
    bus.move_many({1: 1000, 2: 3000})
    print("positions:", bus.read_position(1), bus.read_position(2), bus.read_position(3))
    print("sync read:", bus.sync_read(56, 2, [1, 2, 3]))
