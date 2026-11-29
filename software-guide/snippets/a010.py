"""a010.py - read depth frames from a Sipeed MaixSense A010 over USB serial.

Frame: 00 FF | length (2 bytes) | 16-byte info | pixels | checksum | DD
Sipeed doesn't publish every field, so this parser checks itself as it goes.
"""
import time
import numpy as np
import serial


class A010:
    def __init__(self, port, baud=115200, ser=None):
        self.ser = ser if ser is not None else serial.Serial(port, baud, timeout=1)
        for cmd in ("AT+BINN=1", "AT+UNIT=0", "AT+FPS=10", "AT+DISP=3"):
            self.ser.write((cmd + "\r").encode())      # DISP=3: screen + USB
            time.sleep(0.1)
        self.ser.reset_input_buffer()

    def read_frame(self, side=100):
        """Returns a side x side array of raw pixel values (0..255)."""
        while True:
            if self.ser.read(1) != b"\x00" or self.ser.read(1) != b"\xff":
                continue                                # hunt for the header
            length = int.from_bytes(self.ser.read(2), "little")
            body = self.ser.read(length)
            if body[-1:] != b"\xdd":                    # length may exclude checksum + tail
                body += self.ser.read(2)
            if len(body) != 16 + side * side + 2 or body[-1] != 0xDD:
                continue
            frame = b"\x00\xff" + length.to_bytes(2, "little") + body
            if sum(frame[:-2]) & 0xFF != frame[-2]:
                continue                                # corrupted: drop it
            pixels = np.frombuffer(body[16:16 + side * side], dtype=np.uint8)
            return pixels.reshape(side, side)


def to_mm(raw, unit=0):
    """UNIT=0: d = (p / 5.1)^2 mm (fine near, coarse far). UNIT=n: d = p * n mm."""
    raw = raw.astype(np.float32)
    return (raw / 5.1) ** 2 if unit == 0 else raw * unit


# Rough intrinsics from the 70 x 60 degree field of view (calibrate to do better).
FX = 50 / np.tan(np.radians(35))    # ~71.4 px
FY = 50 / np.tan(np.radians(30))    # ~86.6 px
CX = CY = 49.5


def pixel_to_xyz(u, v, z_mm):
    """Pinhole back-projection, assuming the value is depth along the optical axis."""
    return np.array([(u - CX) * z_mm / FX, (v - CY) * z_mm / FY, z_mm])


def object_height_mm(depth_mm, box, table_mm):
    """Height of whatever is inside box=(u0, v0, u1, v1), for a camera looking
    straight down at a table table_mm away. Median ignores speckle."""
    u0, v0, u1, v1 = box
    top = np.median(depth_mm[v0:v1, u0:u1])
    return table_mm - top


if __name__ == "__main__":
    import sys
    cam = A010(sys.argv[1])
    d = to_mm(cam.read_frame())
    print("centre distance (mm):", d[50, 50], " nearest (mm):", d.min())
