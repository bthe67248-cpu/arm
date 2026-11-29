"""feetech_bus.py - a tiny driver for Feetech-style TTL serial bus servos.

Works with the STS-style register map (your HD1910M register dump matches it).
Needs: pip install pyserial
"""
import time
import serial

# Instructions
PING, READ, WRITE, SYNC_READ, SYNC_WRITE = 0x01, 0x02, 0x03, 0x82, 0x83
BROADCAST_ID = 0xFE

# Registers (STS-style map; 2-byte values are little-endian)
ADDR_ID = 5
ADDR_MIN_ANGLE = 9          # 2 bytes, EEPROM
ADDR_MAX_ANGLE = 11         # 2 bytes, EEPROM
ADDR_TORQUE_ENABLE = 40     # 0 = limp, 1 = holding
ADDR_ACCEL = 41
ADDR_GOAL_POSITION = 42     # 2 bytes, 0..4095
ADDR_GOAL_SPEED = 46        # 2 bytes
ADDR_TORQUE_LIMIT = 48      # 2 bytes, 0..1000 (RAM copy)
ADDR_LOCK = 55              # 0 = EEPROM writable, 1 = locked
ADDR_PRESENT_POSITION = 56  # 2 bytes
ADDR_PRESENT_VOLTAGE = 62   # 1 byte, units of 0.1 V
ADDR_PRESENT_TEMP = 63      # 1 byte, deg C
ADDR_PRESENT_CURRENT = 69   # 2 bytes, raw counts


def checksum(body: bytes) -> int:
    """Feetech checksum: bitwise NOT of the byte sum, low 8 bits."""
    return (~sum(body)) & 0xFF


def build_packet(servo_id: int, instruction: int, params: bytes = b"") -> bytes:
    """FF FF ID LEN INSTR PARAMS... CHECKSUM, where LEN = len(params) + 2."""
    body = bytes([servo_id, len(params) + 2, instruction]) + bytes(params)
    return b"\xff\xff" + body + bytes([checksum(body)])


def u16(value: int) -> bytes:
    """Unsigned 16-bit, low byte first."""
    return bytes([value & 0xFF, (value >> 8) & 0xFF])


def sign_magnitude(raw: int, sign_bit: int = 15) -> int:
    """Speed and position use a sign bit, not two's complement (load uses bit 10)."""
    magnitude = raw & ((1 << sign_bit) - 1)
    return -magnitude if raw & (1 << sign_bit) else magnitude


class ServoError(Exception):
    pass


class FeetechBus:
    def __init__(self, port, baud=1_000_000, timeout=0.02, echo=False, ser=None):
        # echo=True only if your adapter hands you back your own transmitted bytes
        # (a DIY half-duplex circuit can; a USB bus adapter normally does not).
        self.ser = ser if ser is not None else serial.Serial(port, baud, timeout=timeout)
        self.echo = echo

    # ---- low level -------------------------------------------------------
    def _send(self, packet: bytes):
        self.ser.reset_input_buffer()
        self.ser.write(packet)
        if self.echo:
            self.ser.read(len(packet))

    def _read_exact(self, n: int) -> bytes:
        data = self.ser.read(n)
        if len(data) != n:
            raise ServoError(f"timeout: wanted {n} bytes, got {len(data)}")
        return data

    def _read_status(self):
        """Returns (servo_id, error_byte, params)."""
        # Hunt for the FF FF header (skips any noise before it).
        prev = None
        for _ in range(64):
            b = self._read_exact(1)[0]
            if prev == 0xFF and b == 0xFF:
                break
            prev = b
        else:
            raise ServoError("no header")
        servo_id, length = self._read_exact(2)
        rest = self._read_exact(length)          # error, params..., checksum
        error, params, chk = rest[0], rest[1:-1], rest[-1]
        if checksum(bytes([servo_id, length]) + rest[:-1]) != chk:
            raise ServoError(f"bad checksum from servo {servo_id}")
        return servo_id, error, params

    # ---- instructions ----------------------------------------------------
    def ping(self, servo_id: int) -> bool:
        self._send(build_packet(servo_id, PING))
        try:
            sid, err, _ = self._read_status()
            return sid == servo_id
        except ServoError:
            return False

    def read(self, servo_id: int, address: int, length: int) -> bytes:
        self._send(build_packet(servo_id, READ, bytes([address, length])))
        sid, err, params = self._read_status()
        if err:
            raise ServoError(f"servo {sid} error flags 0x{err:02X}")
        return params

    def write(self, servo_id: int, address: int, data: bytes):
        self._send(build_packet(servo_id, WRITE, bytes([address]) + bytes(data)))
        if servo_id != BROADCAST_ID:            # broadcast gets no reply
            sid, err, _ = self._read_status()
            if err:
                raise ServoError(f"servo {sid} error flags 0x{err:02X}")

    def sync_write(self, address: int, per_servo: dict):
        """One packet, many servos, same register. per_servo = {id: bytes}."""
        data_len = len(next(iter(per_servo.values())))
        params = bytes([address, data_len])
        for sid, data in per_servo.items():
            assert len(data) == data_len
            params += bytes([sid]) + bytes(data)
        self._send(build_packet(BROADCAST_ID, SYNC_WRITE, params))  # no reply

    def sync_read(self, address: int, length: int, ids):
        """One request; each servo answers in turn. Returns {id: bytes}."""
        self._send(build_packet(BROADCAST_ID, SYNC_READ,
                                bytes([address, length]) + bytes(ids)))
        out = {}
        for _ in ids:
            sid, err, params = self._read_status()
            out[sid] = params
        return out

    # ---- helpers ---------------------------------------------------------
    def read_position(self, servo_id: int) -> int:
        lo, hi = self.read(servo_id, ADDR_PRESENT_POSITION, 2)
        return lo | (hi << 8)

    def set_torque(self, servo_id: int, on: bool):
        self.write(servo_id, ADDR_TORQUE_ENABLE, bytes([1 if on else 0]))

    def hold_here(self, servo_id: int):
        """Torque on WITHOUT a jump: first make the goal equal where it is now.
        A servo turns on toward whatever old goal is still in its register."""
        self.write(servo_id, ADDR_GOAL_POSITION, u16(self.read_position(servo_id)))
        self.set_torque(servo_id, True)

    def move_many(self, targets: dict):
        """targets = {id: goal_ticks}. All servos start moving together."""
        self.sync_write(ADDR_GOAL_POSITION, {sid: u16(t) for sid, t in targets.items()})

    def status(self, servo_id: int) -> dict:
        volts = self.read(servo_id, ADDR_PRESENT_VOLTAGE, 1)[0] / 10
        temp = self.read(servo_id, ADDR_PRESENT_TEMP, 1)[0]
        lo, hi = self.read(servo_id, ADDR_PRESENT_CURRENT, 2)
        return {"volts": volts, "temp_C": temp, "current_raw": lo | (hi << 8)}


if __name__ == "__main__":
    import sys
    bus = FeetechBus(sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0")
    for sid in range(1, 11):
        if bus.ping(sid):
            print(f"found servo {sid}: position {bus.read_position(sid)}, {bus.status(sid)}")
