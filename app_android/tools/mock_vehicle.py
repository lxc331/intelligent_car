#!/usr/bin/env python3
"""Local CarPilot test vehicle: rosbridge WebSocket + MJPEG camera.

This is a development aid, not a real robot driver. It implements only the
rosbridge publish/subscribe messages and camera endpoint CarPilot uses.

    python tools/mock_vehicle.py
    # ws://127.0.0.1:9090/  http://127.0.0.1:8080/stream?topic=/image_raw&type=mjpeg
    # Optional inspection endpoint: http://127.0.0.1:8080/mock/status

From inside the MuMu emulator, use host 10.0.2.2 (the emulator's alias for
this computer). Requires: pip install websockets Pillow
"""

from __future__ import annotations

import argparse
import asyncio
import io
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

from PIL import Image, ImageDraw, ImageFont
from websockets.asyncio.server import serve
from websockets.exceptions import ConnectionClosed


class VehicleState:
    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.reset_locked()

    def reset_locked(self) -> None:
        self.twist_total = 0
        self.stop_total = 0
        self.nonzero_twist_total = 0
        self.servo_total = 0
        self.last_nonzero_twist = None
        self.last_twist = None
        self.last_servo = None
        self.recent = []
        self.connections = 0

    def reset(self) -> None:
        with self.lock:
            connections = self.connections
            self.reset_locked()
            self.connections = connections

    def record(self, topic: str, message: dict, log_path: str | None) -> None:
        now = time.time()
        with self.lock:
            if topic == "/controller/cmd_vel":
                self.twist_total += 1
                linear = message.get("linear") or {}
                angular = message.get("angular") or {}
                moving = is_motion(message)
                self.last_twist = message
                if moving:
                    self.nonzero_twist_total += 1
                    self.last_nonzero_twist = message
                else:
                    self.stop_total += 1
            elif topic == "/ros_robot_controller/pwm_servo/set_state":
                self.servo_total += 1
                self.last_servo = message
            entry = {"time": round(now, 3), "topic": topic, "msg": message}
            self.recent.append(entry)
            self.recent = self.recent[-40:]
        age = "live" if topic != "/controller/cmd_vel" or is_motion(message) else "zero"
        print(f"[ROS] {topic} ({age}) {json.dumps(message, ensure_ascii=False)}", flush=True)
        if log_path:
            with self.lock, open(log_path, "a", encoding="utf-8") as handle:
                handle.write(json.dumps(entry, ensure_ascii=False) + "\n")

    def snapshot(self) -> dict:
        with self.lock:
            return {
                "connections": self.connections,
                "twist_total": self.twist_total,
                "stop_total": self.stop_total,
                "nonzero_twist_total": self.nonzero_twist_total,
                "servo_total": self.servo_total,
                "last_nonzero_twist": self.last_nonzero_twist,
                "last_twist": self.last_twist,
                "last_servo": self.last_servo,
                "recent": self.recent,
            }


STATE = VehicleState()


def is_motion(twist: dict) -> bool:
    linear = twist.get("linear") or {}
    angular = twist.get("angular") or {}
    return any(abs(float(linear.get(axis, 0.0))) > 1e-9 for axis in ("x", "y", "z")) or any(
        abs(float(angular.get(axis, 0.0))) > 1e-9 for axis in ("x", "y", "z")
    )


def odom_payload() -> str:
    yaw = math.radians(90.0)
    return json.dumps({
        "op": "publish",
        "topic": "/odom",
        "msg": {
            "header": {"frame_id": "odom"},
            "pose": {"pose": {
                "position": {"x": 1.25, "y": -0.5, "z": 0.0},
                "orientation": {"x": 0.0, "y": 0.0, "z": math.sin(yaw / 2), "w": math.cos(yaw / 2)},
            }},
            "twist": {"twist": {"linear": {"x": 0.0, "y": 0.0, "z": 0.0},
                                "angular": {"x": 0.0, "y": 0.0, "z": 0.0}}},
        },
    }, ensure_ascii=False)


def battery_payload() -> str:
    return json.dumps({
        "op": "publish",
        "topic": "/ros_robot_controller/battery",
        # Same shape as the real ros_robot_controller topic: Float32 in millivolts.
        "msg": {"data": 12600.0},
    })


def make_mock_jpeg() -> bytes:
    width, height = 640, 360
    image = Image.new("RGB", (width, height), "#071A22")
    draw = ImageDraw.Draw(image)
    # A simple perspective grid gives the preview obvious geometry to verify.
    for x in range(-320, width + 321, 80):
        draw.line((x, height, width // 2 + (x - width // 2) // 5, height // 2), fill="#135566", width=2)
    for y in (height // 2, 235, 285, 320, 345):
        draw.line((0, y, width, y), fill="#135566", width=2)
    draw.rectangle((12, 12, width - 12, height - 12), outline="#38D9CD", width=3)
    try:
        font_big = ImageFont.load_default(size=34)
        font_small = ImageFont.load_default(size=20)
    except TypeError:
        font_big = ImageFont.load_default()
        font_small = ImageFont.load_default()
    draw.text((34, 34), "CARPILOT / MOCK CAMERA", fill="#E9FAFF", font=font_big)
    draw.text((36, 88), "LIVE TEST FEED  |  NOT A REAL ROBOT", fill="#54E5D4", font=font_small)
    draw.ellipse((width - 140, 110, width - 36, 214), outline="#FFB454", width=6)
    draw.line((width - 140, 162, width - 36, 162), fill="#FFB454", width=3)
    draw.line((width - 88, 110, width - 88, 214), fill="#FFB454", width=3)
    label = MOCK_LABEL
    half_box = max(55, len(label) * 8 + 16)
    draw.rectangle((width // 2 - half_box, 255, width // 2 + half_box, 305), outline="#54E5D4", width=3)
    draw.text((width // 2, 280), label, fill="#E9FAFF", font=font_small, anchor="mm")
    buffer = io.BytesIO()
    image.save(buffer, format="JPEG", quality=82, optimize=True)
    return buffer.getvalue()


MOCK_LABEL = "CAR 01"
FRAME = make_mock_jpeg()


class CameraHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.0"

    def log_message(self, fmt: str, *args) -> None:
        # Keep stdout readable: report only new camera/status requests.
        if self.path.startswith("/mock/"):
            return
        if self.path.startswith("/stream"):
            print(f"[HTTP] camera stream opened from {self.client_address[0]}", flush=True)
        else:
            print(f"[HTTP] {self.command} {self.path}", flush=True)

    def _json(self, document: dict, status: int = 200) -> None:
        body = json.dumps(document, ensure_ascii=False, indent=2).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:
        path = urlparse(self.path).path
        if path == "/mock/status":
            self._json({**STATE.snapshot(), "label": MOCK_LABEL})
            return
        if path != "/stream":
            self._json({"error": "try /stream?topic=/image_raw&type=mjpeg or /mock/status"}, 404)
            return
        self.send_response(200)
        self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
        self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
        self.send_header("Pragma", "no-cache")
        self.end_headers()
        try:
            while True:
                header = (
                    b"--frame\r\nContent-Type: image/jpeg\r\n"
                    + f"Content-Length: {len(FRAME)}\r\n\r\n".encode("ascii")
                )
                self.wfile.write(header)
                self.wfile.write(FRAME)
                self.wfile.write(b"\r\n")
                self.wfile.flush()
                time.sleep(CAMERA_INTERVAL)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
            print("[HTTP] camera stream closed", flush=True)

    def do_POST(self) -> None:
        if urlparse(self.path).path == "/mock/reset":
            STATE.reset()
            self._json({"ok": True})
        else:
            self._json({"error": "not found"}, 404)


CAMERA_INTERVAL = 0.2


async def robot_handler(websocket) -> None:
    peer = getattr(websocket, "remote_address", ("?", 0))
    print(f"[ROS] client connected: {peer}", flush=True)
    with STATE.lock:
        STATE.connections += 1
    subscribed = set()
    last_telemetry = 0.0
    try:
        while True:
            try:
                raw = await asyncio.wait_for(websocket.recv(), timeout=0.2)
                if isinstance(raw, bytes):
                    raw = raw.decode("utf-8", errors="replace")
                message = json.loads(raw)
                op = message.get("op")
                topic = message.get("topic")
                if op == "subscribe" and topic:
                    subscribed.add(topic)
                    print(f"[ROS] subscribe {topic}", flush=True)
                    if topic == "/odom":
                        await websocket.send(odom_payload())
                    elif topic == "/ros_robot_controller/battery":
                        await websocket.send(battery_payload())
                elif op == "unsubscribe" and topic:
                    subscribed.discard(topic)
                elif op == "publish" and topic:
                    STATE.record(topic, message.get("msg") or {}, AI_ARGS.command_log)
            except TimeoutError:
                pass
            now = time.monotonic()
            if now - last_telemetry >= 0.4:
                last_telemetry = now
                if "/odom" in subscribed:
                    await websocket.send(odom_payload())
                if "/ros_robot_controller/battery" in subscribed:
                    await websocket.send(battery_payload())
    except ConnectionClosed:
        pass
    finally:
        with STATE.lock:
            STATE.connections = max(0, STATE.connections - 1)
        print("[ROS] client disconnected", flush=True)


async def async_main(ws_port: int) -> None:
    async with serve(robot_handler, "0.0.0.0", ws_port):
        print(f"[ROS] rosbridge mock on ws://0.0.0.0:{ws_port}/", flush=True)
        await asyncio.Future()


def main() -> None:
    global AI_ARGS, CAMERA_INTERVAL, FRAME, MOCK_LABEL
    parser = argparse.ArgumentParser(description="CarPilot local mock vehicle (rosbridge + MJPEG)")
    parser.add_argument("--ws-port", type=int, default=9090)
    parser.add_argument("--http-port", type=int, default=8080)
    parser.add_argument("--frame-ms", type=int, default=200, help="MJPEG frame interval, default 200 ms")
    parser.add_argument("--label", default="CAR 01", help="visible camera/test label, e.g. CAR 02")
    parser.add_argument("--command-log", help="optional JSONL file recording every published ROS command")
    AI_ARGS = parser.parse_args()
    MOCK_LABEL = AI_ARGS.label
    FRAME = make_mock_jpeg()
    CAMERA_INTERVAL = max(0.05, AI_ARGS.frame_ms / 1000.0)
    httpd = ThreadingHTTPServer(("0.0.0.0", AI_ARGS.http_port), CameraHandler)
    httpd.daemon_threads = True
    threading.Thread(target=httpd.serve_forever, name="mock-camera", daemon=True).start()
    print(f"[HTTP] MJPEG mock on http://0.0.0.0:{AI_ARGS.http_port}/stream?topic=/image_raw&type=mjpeg", flush=True)
    print(f"[HTTP] inspect commands at http://127.0.0.1:{AI_ARGS.http_port}/mock/status", flush=True)
    try:
        asyncio.run(async_main(AI_ARGS.ws_port))
    except KeyboardInterrupt:
        print("mock vehicle stopped", flush=True)
    finally:
        httpd.shutdown()


if __name__ == "__main__":
    main()
