import argparse
import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from threading import Lock
import time
import webbrowser

import serial

STEP = 5
MIN_STEP = 1
MAX_STEP = 30
MIN_ANGLE = 10
MAX_ANGLE = 160
# Joints are ordered calf, thigh, shoulder. Each pair is (driver port, reference angle).
LEGS = (
    {"name": "左前腿", "joints": ((9, 96), (10, 93), (11, 95))},
    {"name": "右前腿", "joints": ((12, 83), (13, 97), (14, 86))},
    {"name": "左后腿", "joints": ((1, 97), (2, 88), (3, 90))},
    {"name": "右后腿", "joints": ((4, 96), (5, 95), (6, 89))},
)
CHANNELS = tuple(channel for leg in LEGS for channel, _ in leg["joints"])
FIRMWARE_ID = "SERVO-CONSOLE 6"
LEGACY_FIRMWARE_ID = "SERVO-CONSOLE 5"
USB_BAUD = 115200
LEGACY_USB_BAUD = 9600
PAGE = Path(__file__).with_name("index.html")


class ServoConsole:
    def __init__(self, port):
        self.port = port
        self.device = None
        self.batched = False
        self.angles = dict.fromkeys(CHANNELS)
        self.lock = Lock()

    def status(self):
        with self.lock:
            return self.snapshot()

    def snapshot(self):
        return {
            "connected": self.device is not None,
            "port": self.port,
            "angles": self.angles.copy(),
            "legs": LEGS,
            "range": [MIN_ANGLE, MAX_ANGLE],
            "step": STEP,
            "step_range": [MIN_STEP, MAX_STEP],
            "walk_ready": self.batched,
            "baud": USB_BAUD if self.batched else LEGACY_USB_BAUD,
        }

    def close_device(self):
        if self.device is not None:
            device, self.device = self.device, None
            self.batched = False
            device.close()

    def connect(self):
        with self.lock:
            if self.device is not None:
                return self.snapshot()
            try:
                self.device = serial.Serial(self.port, USB_BAUD, timeout=1.2, write_timeout=1)
                time.sleep(1.8)
                self.device.reset_input_buffer()
                firmware_id = self.exchange("?\n")
                if firmware_id != FIRMWARE_ID:
                    self.device.baudrate = LEGACY_USB_BAUD
                    self.device.reset_input_buffer()
                    firmware_id = self.exchange("?\n")
                if firmware_id not in (FIRMWARE_ID, LEGACY_FIRMWARE_ID):
                    raise RuntimeError("UNO 未返回固件版本。")
            except (serial.SerialException, RuntimeError) as error:
                self.close_device()
                raise RuntimeError(f"无法连接 {self.port}。请确认 UNO 已接入，并关闭 Arduino 串口监视器。") from error
            self.batched = firmware_id == FIRMWARE_ID
            self.angles = dict.fromkeys(CHANNELS)
            return self.snapshot()

    def disconnect(self):
        with self.lock:
            self.close_device()
            return self.snapshot()

    def exchange(self, request):
        self.device.write(request.encode("ascii"))
        return self.device.readline().decode("ascii", errors="replace").strip()

    def move(self, channel, direction, step=STEP):
        if type(channel) is not int or channel not in CHANNELS:
            raise ValueError("通道必须是 S1–S6 或 S9–S14。")
        if type(direction) is not int or direction not in (-1, 0, 1):
            raise ValueError("指令只能为减小、回中或增大。")
        if type(step) is not int or not MIN_STEP <= step <= MAX_STEP:
            raise ValueError("每步角度超出范围。")
        with self.lock:
            previous = self.angles[channel]
            angle = 90
            if direction:
                angle = (previous if previous is not None else 90) + direction * step
                angle = max(MIN_ANGLE, min(MAX_ANGLE, angle))
            return self.send_targets({channel: angle})

    def set_targets(self, targets):
        if not targets:
            raise ValueError("请至少填写一个目标角。")
        for channel, angle in targets.items():
            if type(channel) is not int or channel not in CHANNELS:
                raise ValueError("通道必须是 S1–S6 或 S9–S14。")
            if type(angle) is not int or not MIN_ANGLE <= angle <= MAX_ANGLE:
                raise ValueError(f"S{channel} 的目标角须为 {MIN_ANGLE}–{MAX_ANGLE}° 的整数。")
        with self.lock:
            return self.send_targets(targets)

    def send_targets(self, targets):
        if self.device is None:
            raise RuntimeError("请先连接 UNO。")
        changed = {channel: angle for channel, angle in targets.items() if angle != self.angles[channel]}
        if self.batched and len(changed) > 1:
            command = "!" + "".join(f"{changed.get(channel, 0):02x}" for channel in CHANNELS)
            try:
                if self.exchange(command + "\n") != f"OK {command}":
                    raise RuntimeError("UNO 未确认整帧指令。")
            except (serial.SerialException, RuntimeError) as error:
                self.angles.update(dict.fromkeys(changed))
                self.close_device()
                raise RuntimeError("整帧指令未确认，已停止下发。请检查 USB 后重新连接。") from error
            self.angles.update(changed)
            return self.snapshot()
        for channel, angle in changed.items():
            try:
                if self.exchange(f"{channel} {angle}\n") != f"OK {channel} {angle}":
                    raise RuntimeError("UNO 未确认串口指令。")
            except (serial.SerialException, RuntimeError) as error:
                self.close_device()
                self.angles[channel] = None
                raise RuntimeError(f"S{channel} 指令未确认，已停止下发。请检查 USB 后重新连接。") from error
            self.angles[channel] = angle
        return self.snapshot()


class Handler(BaseHTTPRequestHandler):
    def send_data(self, status, data, content_type):
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(data)

    def send_json(self, data, status=200):
        self.send_data(status, json.dumps(data, ensure_ascii=False).encode("utf-8"), "application/json; charset=utf-8")

    def do_GET(self):
        if self.path == "/":
            self.send_data(200, PAGE.read_bytes(), "text/html; charset=utf-8")
        elif self.path == "/api/status":
            self.send_json(self.server.console.status())
        else:
            self.send_error(404)

    def do_POST(self):
        if self.headers.get("Origin") != self.server.origin or self.headers.get_content_type() != "application/json":
            self.send_json({"error": "请从本机控制台页面发出指令。"}, 403)
            return
        console = self.server.console
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if size < 2 or size > 256:
                raise ValueError("请求格式无效。")
            data = json.loads(self.rfile.read(size))
            if not isinstance(data, dict):
                raise ValueError("请求格式无效。")
            if self.path == "/api/connect":
                self.send_json(console.connect())
            elif self.path == "/api/disconnect":
                self.send_json(console.disconnect())
            elif self.path == "/api/move":
                self.send_json(console.move(data.get("channel"), data.get("direction"), data.get("step", STEP)))
            elif self.path == "/api/targets":
                self.send_json(console.set_targets({int(channel): angle for channel, angle in data.items()}))
            else:
                self.send_error(404)
        except (ValueError, UnicodeError) as error:
            message = str(error) if type(error) is ValueError else "请求里的指令无效。"
            self.send_json({"error": message}, 400)
        except (serial.SerialException, RuntimeError) as error:
            self.send_json({"error": str(error), **console.status()}, 409)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--serial-port", default="COM6")
    parser.add_argument("--http-port", default=8765, type=int)
    parser.add_argument('--open', action='store_true')
    args = parser.parse_args()
    with ThreadingHTTPServer(("127.0.0.1", args.http_port), Handler) as http:
        http.console = ServoConsole(args.serial_port)
        http.origin = f"http://127.0.0.1:{http.server_port}"
        print(http.origin, flush=True)
        if args.open:
            webbrowser.open(http.origin)
        try:
            http.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            http.console.disconnect()


if __name__ == "__main__":
    main()

