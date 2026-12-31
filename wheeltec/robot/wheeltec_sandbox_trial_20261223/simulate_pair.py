"""Run two in-memory WHEELTEC vehicles on loopback. No ROS, serial or LAN connections."""
from __future__ import annotations

from contextlib import ExitStack
import json
import math
from pathlib import Path
import signal
import tempfile
import threading
import time
from types import SimpleNamespace

from cruise_control import CARS, CruiseControl, control_server
from road_planner import RoadNetwork, RouteLibrary
from route_controller import AckermannPurePursuit, LOOP_IDS, build_dense_route, load_voltage_limits, network_file, wrap_angle

ROOT = Path(__file__).resolve().parents[2]
NETWORK = network_file(ROOT)


class SimulatedCar(CruiseControl):
    def __init__(self, vehicle_id, path, *, library=None):
        number = CARS[vehicle_id][0]
        args = SimpleNamespace(vehicle_id=vehicle_id, min_turning_r=0.30, max_wz=0.55,
                               obstacle_stop_m=0.45, traffic_lights=number == 3,
                               road_network=NETWORK, stop_offset_m=0.27,
                               udp_host="127.0.0.1", udp_port=0)
        tracker = AckermannPurePursuit(path, closed=True)
        limits = load_voltage_limits(ROOT / "config/test_voltage.json", vehicle_id)
        super().__init__(args, tracker, lambda vx, wz: None, limits, library=library)
        self.position = path[0 if number == 3 else len(path) // 2]
        self.last_light = -1

    def status(self):
        state = super().status()
        state["simulated"] = True
        if state["pose"]:
            state["pose"]["source"] = "simulation"
        return state

    def advance(self, now, dt):
        # Feed the production decoder through its own private loopback UDP socket.
        if self.lights and int(now) != self.last_light:
            self.last_light = int(now)
            h, v = ("green", "red") if int(now / 12) % 2 else ("red", "green")
            msg = json.dumps(dict(type="traffic_signal", h=h, v=v)).encode()
            self.lights.sock.sendto(msg, self.lights.sock.getsockname())
        with self.lock:
            x, y, yaw = self.position
            vx, wz = self.output
            heading = yaw + wz * dt / 2
            self.position = (x + vx * dt * math.cos(heading), y + vx * dt * math.sin(heading),
                             wrap_angle(yaw + wz * dt))
            self.tick((*self.position, 0.0), 12.1, 2.0, "", dict(
                raw_fresh=True, stopped=not (vx or wz), scan=True, scan_age_ms=0,
                odom=dict(x=x, y=y, yaw=yaw, vx=vx, wz=wz), imu=True, ekf=True))


def main():
    path = build_dense_route(NETWORK, LOOP_IDS)
    stop = threading.Event()
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: stop.set())
    with ExitStack() as stack:
        cars = []
        graph = RoadNetwork(NETWORK, ROOT / "maps/sandbox_track_20261102_9610ae51/original")
        folder = Path(stack.enter_context(tempfile.TemporaryDirectory()))
        for vid, (_, _, _, port) in CARS.items():
            library = RouteLibrary(folder / (vid + ".json"), graph)
            car = SimulatedCar(vid, path, library=library)
            cars.append(car)
            if car.lights:
                stack.callback(car.lights.sock.close)
            server = stack.enter_context(control_server(car, "127.0.0.1", port))
            threading.Thread(target=server.serve_forever, args=(0.1,), daemon=True).start()
            stack.callback(server.shutdown)
            print(f"模拟车贴 {int(vid[-2:])} 号 · 127.0.0.1:{port} · 初始待机", flush=True)
        last = time.monotonic()
        while not stop.wait(0.05):
            now = time.monotonic()
            for car in cars:
                car.advance(now, min(0.1, now - last))
            last = now


if __name__ == "__main__":
    main()
