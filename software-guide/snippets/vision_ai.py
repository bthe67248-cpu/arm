"""vision_ai.py - read object boxes from the Grove Vision AI V2 (SSCMA firmware).

The board speaks AT commands over its USB serial port and answers in JSON lines.
"""
import base64
import json
import serial


class VisionAI:
    def __init__(self, port, baud=921600, ser=None):
        self.ser = ser if ser is not None else serial.Serial(port, baud, timeout=1)

    def send(self, cmd: str):
        self.ser.write((cmd + "\r").encode())

    def start(self, with_image=False):
        # AT+INVOKE=<times>,<differed>,<result_only>
        #   times=-1: keep running; differed=0: report every frame;
        #   result_only=1: boxes only, 0: also a base64 JPEG of the frame
        self.send(f"AT+INVOKE=-1,0,{0 if with_image else 1}")

    def stop(self):
        self.send("AT+BREAK")

    def events(self):
        """Yields the 'data' dict of each inference event."""
        while True:
            line = self.ser.readline().strip()        # replies look like \r{...}\n
            if not line.startswith(b"{"):
                continue
            try:
                msg = json.loads(line)
            except json.JSONDecodeError:
                continue                               # half a line: skip it
            if msg.get("type") == 1 and msg.get("name") == "INVOKE" and msg.get("code") == 0:
                yield msg["data"]


def boxes(data):
    """[(cx, cy, w, h, score, class_id)]; cx, cy = box centre in pixels."""
    return [tuple(b) for b in data.get("boxes", [])]


def jpeg(data):
    """The frame as JPEG bytes, if you started with with_image=True."""
    return base64.b64decode(data["image"]) if "image" in data else None


if __name__ == "__main__":
    import sys
    cam = VisionAI(sys.argv[1])
    cam.start()
    for data in cam.events():
        for cx, cy, w, h, score, cls in boxes(data):
            print(f"class {cls} at ({cx}, {cy}) size {w}x{h} score {score}")
