"""HTTP receiver for violation snapshots sent from another sandbox control host.

This listener is separate from the vehicle HTTP API: it only accepts and serves
snapshots, so the vehicle control endpoints stay bound to loopback.
"""

from __future__ import annotations

import base64
import binascii
import json
import os
import re
import socket
import threading
from contextlib import contextmanager
from email.parser import BytesParser
from email.policy import default as default_email_policy
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

from app_1_2.core.violations import MAX_IMAGE_BYTES, ViolationStore

DEFAULT_VIOLATION_HOST = "0.0.0.0"
DEFAULT_VIOLATION_PORT = 8767
DEFAULT_WEB_ORIGINS = ("http://127.0.0.1:8765", "http://localhost:8765")
DEFAULT_STORE_DIR = Path(__file__).resolve().parent / "data" / "violations"
MAX_BODY_BYTES = 8 * 1024 * 1024
IMAGE_ROUTE = re.compile(r"^/api/violations/([a-z0-9-]{6,40})/image$")
_FIELD_ALIASES = {
    "violation_type": ("violation_type", "type"),
    "location": ("location", "place"),
    "note": ("note", "remark"),
    "captured_at": ("captured_at", "timestamp", "time"),
    "capture_id": ("capture_id", "request_id"),
}


def _extract_fields(source: dict) -> dict:
    fields = {}
    for canonical, aliases in _FIELD_ALIASES.items():
        for alias in aliases:
            value = source.get(alias)
            if value not in (None, ""):
                fields[canonical] = value
                break
    return fields


def _parse_multipart(content_type: str, body: bytes) -> tuple[bytes | None, dict]:
    if "\r" in content_type or "\n" in content_type:
        raise ValueError("Content-Type 无效")
    header = f"Content-Type: {content_type}\r\nMIME-Version: 1.0\r\n\r\n".encode("latin-1")
    message = BytesParser(policy=default_email_policy).parsebytes(header + body)
    if not message.is_multipart():
        raise ValueError("请求体不是有效的 multipart/form-data")
    image = None
    fields: dict = {}
    for part in message.iter_parts():
        name = part.get_param("name", header="content-disposition")
        if not name:
            continue
        filename = part.get_filename()
        payload = part.get_payload(decode=True) or b""
        if name in ("image", "file") or filename:
            if image is None and payload:
                image = payload
            continue
        charset = part.get_content_charset() or "utf-8"
        try:
            fields[name] = payload.decode(charset, "replace")
        except LookupError:
            fields[name] = payload.decode("utf-8", "replace")
    return image, fields


def _decode_base64_image(value: str) -> bytes:
    text = value.strip()
    if text.startswith("data:") and "," in text:
        text = text.split(",", 1)[1]
    try:
        return base64.b64decode("".join(text.split()), validate=True)
    except (binascii.Error, ValueError) as exc:
        raise ValueError("image_base64 不是有效的 Base64 图片") from exc


def local_ipv4_addresses() -> list[str]:
    addresses: list[str] = []
    try:
        for address in socket.gethostbyname_ex(socket.gethostname())[2]:
            if address and not address.startswith("127.") and address not in addresses:
                addresses.append(address)
    except OSError:
        pass
    return addresses


class _UnsupportedContent(Exception):
    pass


class ViolationHandler(BaseHTTPRequestHandler):
    server_version = "ClawPiViolationReceiver/0.1"

    def do_OPTIONS(self):
        origin = self.headers.get("Origin")
        method = self.headers.get("Access-Control-Request-Method")
        headers = {
            name.strip().lower()
            for name in self.headers.get("Access-Control-Request-Headers", "").split(",")
            if name.strip()
        }
        if (origin not in self.server.web_origins or not self.path.startswith("/api/")
                or method not in ("GET", "POST", "OPTIONS")
                or headers - {"content-type"}):
            self._json({"error": "未授权的大屏请求"}, status=403)
            return
        self.send_response(204)
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.send_header("Access-Control-Max-Age", "600")
        self.end_headers()

    def do_GET(self):
        parsed = urlparse(self.path)
        query = parse_qs(parsed.query)
        if parsed.path == "/api/health":
            self._json({
                "ok": True,
                "service": "violation_receiver",
                "port": self.server.server_address[1],
                "max_image_bytes": self.server.store.max_image_bytes,
                "max_records": self.server.store.max_records,
                "received": len(self.server.store.list(self.server.store.max_records)),
            })
            return
        if parsed.path == "/api/violations":
            raw_limit = (query.get("limit") or ["12"])[0]
            try:
                limit = int(raw_limit)
            except ValueError:
                limit = 12
            items = self.server.store.list(min(max(limit, 1), self.server.store.max_records))
            self._json({"ok": True, "count": len(items), "items": items})
            return
        image_match = IMAGE_ROUTE.match(parsed.path)
        if image_match:
            try:
                payload, content_type = self.server.store.get_image(image_match.group(1))
            except (KeyError, OSError):
                self._json({"error": "抓拍记录不存在"}, status=404)
                return
            self.send_response(200)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(payload)))
            self.send_header("Cache-Control", "public, max-age=3600, immutable")
            self.end_headers()
            self.wfile.write(payload)
            return
        self._json({"error": "接口不存在"}, status=404)

    def do_POST(self):
        origin = self.headers.get("Origin")
        if origin is not None and origin not in self.server.web_origins:
            self._json({"error": "未授权的请求来源"}, status=403)
            return
        parsed = urlparse(self.path)
        if parsed.path != "/api/violations":
            self._json({"error": "接口不存在"}, status=404)
            return
        try:
            length = int(self.headers.get("Content-Length") or 0)
        except ValueError:
            length = 0
        if length <= 0:
            self._json({"error": "请求体为空或缺少 Content-Length"}, status=411)
            return
        if length > MAX_BODY_BYTES:
            self.close_connection = True
            self._json({"error": "请求体超过 8 MB 上限"}, status=413)
            return
        try:
            body = self.rfile.read(length)
        except OSError:
            return
        content_type = (self.headers.get("Content-Type") or "").split(";", 1)[0].strip().lower()
        try:
            image, fields = self._read_snapshot(content_type, self.headers.get("Content-Type") or "",
                                                parsed, body)
        except ValueError as exc:
            self._json({"ok": False, "error": str(exc)}, status=400)
            return
        except _UnsupportedContent as exc:
            self._json({"ok": False, "error": str(exc)}, status=415)
            return
        try:
            record, duplicate = self.server.store.add(image, fields)
        except ValueError as exc:
            status = 413 if "上限" in str(exc) else 415
            self._json({"ok": False, "error": str(exc)}, status=status)
            return
        except OSError as exc:
            self._json({"ok": False, "error": f"保存抓拍失败: {exc}"}, status=500)
            return
        if not duplicate:
            print(
                f"[违章抓拍] 已接收 {record['id']} "
                f"{record.get('violation_type') or '未分类'} {record.get('location') or ''}".rstrip(),
                flush=True,
            )
        self._json(
            {"ok": True, "duplicate": duplicate, "id": record["id"], "record": record},
            status=200 if duplicate else 201,
        )

    def _read_snapshot(self, mime: str, raw_content_type: str, parsed, body: bytes):
        if mime == "multipart/form-data":
            image, fields = _parse_multipart(raw_content_type, body)
            if not image:
                raise ValueError("multipart 请求缺少 image 文件字段")
            return image, _extract_fields(fields)
        if mime == "application/json":
            try:
                payload = json.loads(body.decode("utf-8"))
            except (UnicodeDecodeError, ValueError) as exc:
                raise ValueError("请求体不是有效的 JSON") from exc
            if not isinstance(payload, dict):
                raise ValueError("JSON 请求体必须是对象")
            encoded = payload.get("image_base64") or payload.get("image")
            if not isinstance(encoded, str) or not encoded.strip():
                raise ValueError("缺少 image_base64")
            return _decode_base64_image(encoded), _extract_fields(payload)
        if mime in ("image/jpeg", "image/jpg", "image/png"):
            query = parse_qs(parsed.query)
            fields = {
                name: values[0]
                for name, values in query.items()
                if values and isinstance(values[0], str)
            }
            return body, _extract_fields(fields)
        raise _UnsupportedContent(
            "Content-Type 须为 multipart/form-data、application/json 或 image/jpeg、image/png"
        )

    def end_headers(self):
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Vary", "Origin")
        origin = self.headers.get("Origin")
        if origin in self.server.web_origins:
            self.send_header("Access-Control-Allow-Origin", origin)
        super().end_headers()

    def _json(self, payload: dict, status: int = 200) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, fmt, *args):
        # Uploads are logged explicitly after a snapshot is stored.
        return


class ViolationServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = os.name != "nt"
    request_queue_size = 32

    def __init__(self, address, store: ViolationStore, web_origins):
        self.store = store
        self.web_origins = frozenset(web_origins)
        super().__init__(address, ViolationHandler)


def build_violation_server(
    host: str = DEFAULT_VIOLATION_HOST,
    port: int = DEFAULT_VIOLATION_PORT,
    *,
    store: ViolationStore | None = None,
    store_dir: Path | str | None = None,
    web_origins=DEFAULT_WEB_ORIGINS,
    max_image_bytes: int = MAX_IMAGE_BYTES,
) -> ViolationServer:
    store = store or ViolationStore(
        Path(store_dir) if store_dir is not None else DEFAULT_STORE_DIR,
        max_image_bytes=max_image_bytes,
    )
    return ViolationServer((host, port), store, web_origins)


@contextmanager
def running_violation_server(
    port: int = DEFAULT_VIOLATION_PORT,
    *,
    host: str = DEFAULT_VIOLATION_HOST,
    store_dir: Path | str | None = None,
    web_origins=DEFAULT_WEB_ORIGINS,
    log=print,
):
    server = build_violation_server(host, port, store_dir=store_dir, web_origins=web_origins)
    actual_port = server.server_address[1]
    thread = threading.Thread(
        target=server.serve_forever,
        kwargs={"poll_interval": 0.35},
        name="violation-receiver",
        daemon=True,
    )
    thread.start()
    local_url = f"http://127.0.0.1:{actual_port}/api/violations"
    lan_urls = [f"http://{address}:{actual_port}/api/violations" for address in local_ipv4_addresses()]
    log(f"违章抓拍接收: {local_url}" + (f"（局域网: {', '.join(lan_urls)}）" if lan_urls else ""))
    try:
        yield server
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)


def main(argv=None) -> int:
    import argparse

    parser = argparse.ArgumentParser(description="ClawPi violation snapshot receiver")
    parser.add_argument("--host", default=DEFAULT_VIOLATION_HOST)
    parser.add_argument("--port", type=int, default=DEFAULT_VIOLATION_PORT)
    parser.add_argument("--store-dir", type=Path, default=DEFAULT_STORE_DIR)
    parser.add_argument("--web-origin", action="append", default=[])
    args = parser.parse_args(argv)
    origins = (*DEFAULT_WEB_ORIGINS, *args.web_origin)
    try:
        with running_violation_server(
            args.port, host=args.host, store_dir=args.store_dir, web_origins=origins
        ):
            threading.Event().wait()
    except KeyboardInterrupt:
        return 0
    except OSError as exc:
        print(f"违章抓拍接收未启动（端口 {args.port}）: {exc}", flush=True)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
