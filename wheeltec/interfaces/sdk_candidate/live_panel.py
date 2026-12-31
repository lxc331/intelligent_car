"""Loopback-only read-only panel bridge. No SSH, ROS, drivers or control routes.

Publish ONLY views from a reviewed HostStreamGate observer. Match its sample TTL.
Synthetic CLI demo is labelled everywhere and never represents a physical car.
"""
import argparse
from copy import deepcopy
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
from pathlib import Path
import threading
import time
import uuid

from readonly_state import number, text

HERE = Path(__file__).resolve().parent
CHANNELS = ("voltage", "raw", "filtered")
MODES = ("unbound", "synthetic_local", "vehicle_trial", "historical_replay")


def empty_view(vehicle_id=None, reason="no_source"):
    return dict(mode="readonly_stream_trial", vehicle_id=vehicle_id, session_id=None,
                stream_open=False, reason=reason, channels={
                    k: dict(status="unavailable", data=None, age_upper_ms=None, reason=reason) for k in CHANNELS})


class PanelState:
    """Locked handoff, not a peer authenticator or measurement schema validator."""
    def __init__(self, *, source_mode="unbound", vehicle_id=None, sample_ttl_ms=2000.,
                 push_ttl_ms=750., clock=time.monotonic):
        if source_mode not in MODES:
            raise ValueError("unknown source mode")
        if source_mode != "unbound":
            text(vehicle_id)
        self.source_mode, self.vehicle_id = source_mode, vehicle_id
        self.sample_ttl_ms, self.push_ttl_ms = number(sample_ttl_ms), number(push_ttl_ms)
        if not 0 < self.sample_ttl_ms <= 10000 or not 0 < self.push_ttl_ms <= 1000:
            raise ValueError("invalid panel TTL")
        self.clock, self.lock = clock, threading.Lock()
        self.bridge_id, self.sequence = uuid.uuid4().hex, 0
        self._last_now = self._updated = None
        self._failure = None
        self._view = empty_view(vehicle_id)

    def _now(self):
        now = number(self.clock())
        if now < 0 or (self._last_now is not None and now < self._last_now):
            raise ValueError("panel_clock_invalid")
        self._last_now = now
        return now

    def publish(self, view):
        """Internal observer callback only; never exposed as an HTTP write API."""
        with self.lock:
            try:
                if self._failure is not None or self.source_mode == "unbound":
                    raise ValueError("source_not_admitted")
                now = self._now()
                encoded = json.dumps(view, allow_nan=False, ensure_ascii=False)
                if len(encoded.encode()) > 65536:
                    raise ValueError("host view too large")
                view = json.loads(encoded)
                if (view["mode"] != "readonly_stream_trial" or view["vehicle_id"] != self.vehicle_id or
                        type(view["stream_open"]) is not bool):
                    raise ValueError("host view mismatch")
                if view["session_id"] is not None:
                    text(view["session_id"])
                for kind in CHANNELS:
                    record = view["channels"][kind]
                    if record["status"] not in ("ok", "stale", "unavailable", "error", "unsupported"):
                        raise ValueError("unknown channel status")
                    if record["status"] == "ok":
                        age_key = "recorded_age_ms" if self.source_mode == "historical_replay" else "age_upper_ms"
                        if not isinstance(record["data"], dict) or number(record[age_key]) < 0:
                            raise ValueError("invalid readable metadata")
                        if self.source_mode == "historical_replay":
                            record["age_upper_ms"] = None
                    else:
                        record["data"] = None
                self._view, self._updated = view, now
                self.sequence += 1
            except Exception:
                self._view, self._updated = empty_view(self.vehicle_id, "invalid_host_view"), None
                self._failure = "source_rebind_required"
                raise

    def snapshot(self):
        with self.lock:
            try:
                now = self._now()
            except Exception:
                self._failure = "panel_clock_invalid"
                now = None
            age = None if now is None or self._updated is None else (now - self._updated) * 1000
            view = deepcopy(self._view)
            if self._failure is not None:
                view = empty_view(self.vehicle_id, self._failure)
            elif age is not None and age >= self.push_ttl_ms and view["stream_open"]:
                view = empty_view(self.vehicle_id, "bridge_push_timeout")
            for record in view["channels"].values():
                if not view["stream_open"]:
                    record.update(status="unavailable", data=None, reason=view["reason"])
                elif record["status"] == "ok" and self.source_mode != "historical_replay":
                    record["age_upper_ms"] += age or 0
                    if record["age_upper_ms"] >= self.sample_ttl_ms:
                        record.update(status="stale", data=None, reason="sample_timeout_on_panel")
            return dict(schema="wheeltec.panel.v1", bridge_id=self.bridge_id, sequence=self.sequence,
                        source_mode=self.source_mode, snapshot_age_ms=age,
                        push_ttl_ms=self.push_ttl_ms, sample_ttl_ms=self.sample_ttl_ms, view=view)


def make_server(state, *, port=0, vehicle_api=None):
    files = {"/": ("viewer/live.html", "text/html; charset=utf-8"),
             "/live.js": ("viewer/live.js", "text/javascript; charset=utf-8"),
             "/style.css": ("viewer/style.css", "text/css; charset=utf-8"),
             "/history": ("viewer/dist/index.html", "text/html; charset=utf-8")}
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_GET(self):
            allowed = {"127.0.0.1:" + str(self.server.server_port), "localhost:" + str(self.server.server_port)}
            host = self.headers.get("Host")
            origin = self.headers.get("Origin")
            if (host not in allowed or (origin is not None and origin != "http://" + host) or
                    self.headers.get("Sec-Fetch-Site") == "cross-site"):
                self.send_error(403)
                return
            if self.path == "/api/state":
                body = json.dumps(state.snapshot(), ensure_ascii=False, allow_nan=False).encode()
                mime = "application/json; charset=utf-8"
            elif self.path == "/api/vehicle" and vehicle_api is not None:
                body = json.dumps(vehicle_api.get_bundle(), ensure_ascii=False, allow_nan=False).encode()
                mime = "application/json; charset=utf-8"
            elif self.path in files:
                path, mime = files[self.path]
                body = (HERE / path).read_bytes()
            else:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", mime)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Content-Security-Policy", "default-src 'none'; script-src 'self'; style-src 'self'; connect-src 'self'; base-uri 'none'; frame-ancestors 'none'; form-action 'none'; object-src 'none'")
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_POST(self):
            self.send_error(405)
    server = ThreadingHTTPServer(("127.0.0.1", port), Handler)
    server.daemon_threads = True
    return server


def demo(state, stop):
    """Eight seconds synthetic reading, then stale, then closed. No reconnect."""
    start = time.monotonic()
    session = "synthetic-" + uuid.uuid4().hex
    while not stop.is_set():
        elapsed = time.monotonic() - start
        view = empty_view("local-demo", "receiving")
        view.update(stream_open=elapsed < 10, session_id=session)
        if elapsed < 8:
            view["channels"]["voltage"].update(status="ok", data=dict(voltage_v=11.2), age_upper_ms=0., reason=None)
        elif elapsed < 10:
            view["channels"]["voltage"].update(status="stale", reason="synthetic_source_paused")
        else:
            view["reason"] = "demo_finished"
        state.publish(view)
        if elapsed >= 10 or stop.wait(.05):
            return


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serve", action="store_true")
    parser.add_argument("--demo", action="store_true", help="explicit synthetic local readings, no vehicle")
    parser.add_argument("--port", type=int, default=0)
    args = parser.parse_args(argv)
    if not args.serve:
        parser.error("explicit --serve required; no default listener or vehicle connection")
    state = PanelState(source_mode="synthetic_local", vehicle_id="local-demo") if args.demo else PanelState()
    stop = threading.Event()
    worker = threading.Thread(target=demo, args=(state, stop), daemon=True) if args.demo else None
    with make_server(state, port=args.port) as server:
        if worker is not None:
            worker.start()
        print(json.dumps(dict(url=f"http://127.0.0.1:{server.server_port}/", source_mode=state.source_mode,
                              vehicle_connected=False)), flush=True)
        try:
            server.serve_forever(poll_interval=.1)
        except KeyboardInterrupt:
            pass
        finally:
            stop.set()
            if worker is not None:
                worker.join(timeout=1)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
