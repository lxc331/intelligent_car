"""Persistent store for violation snapshots uploaded by a sandbox control host."""

from __future__ import annotations

import json
import re
import threading
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path

MAX_IMAGE_BYTES = 5 * 1024 * 1024
MAX_RECORDS = 30
_ID_PATTERN = re.compile(r"^[a-z0-9-]{6,40}$")
_FIELD_LIMITS = {
    "violation_type": 40,
    "location": 80,
    "note": 160,
    "capture_id": 80,
}


def detect_image_type(payload: bytes) -> tuple[str, str]:
    """Return (content_type, extension) or raise ValueError for unsupported payloads."""
    if payload.startswith(b"\xff\xd8\xff"):
        return "image/jpeg", "jpg"
    if payload.startswith(b"\x89PNG\r\n\x1a\n"):
        return "image/png", "png"
    raise ValueError("仅支持 JPEG 或 PNG 图片")


def _clean_text(value, limit: int) -> str:
    if value is None:
        return ""
    text = "".join(ch for ch in str(value) if ch >= " " and ch != "\x7f")
    return " ".join(text.split())[:limit]


def _iso_from_ms(ms: float) -> str:
    return datetime.fromtimestamp(ms / 1000, tz=timezone.utc).astimezone().isoformat(
        timespec="seconds"
    )


def _normalize_captured_at(value, fallback_ms: int) -> str:
    if value in (None, ""):
        return _iso_from_ms(fallback_ms)
    if isinstance(value, (int, float)) and not isinstance(value, bool):
        ms = float(value)
        if ms < 1e11:  # seconds rather than milliseconds
            ms *= 1000
        if 946684800000 <= ms <= 4102444800000:
            return _iso_from_ms(ms)
        return _iso_from_ms(fallback_ms)
    if isinstance(value, str):
        text = value.strip()
        if not text:
            return _iso_from_ms(fallback_ms)
        if re.fullmatch(r"\d{9,13}(\.\d+)?", text):
            return _normalize_captured_at(float(text), fallback_ms)
        try:
            moment = datetime.fromisoformat(text.replace("Z", "+00:00"))
        except ValueError:
            return _iso_from_ms(fallback_ms)
        if moment.tzinfo is None:
            moment = moment.astimezone()
        return moment.isoformat(timespec="seconds")
    return _iso_from_ms(fallback_ms)


class ViolationStore:
    """Thread-safe image store; persists an index and image files under one directory."""

    def __init__(self, directory: Path, *, max_image_bytes: int = MAX_IMAGE_BYTES,
                 max_records: int = MAX_RECORDS):
        self.directory = Path(directory)
        self.max_image_bytes = max_image_bytes
        self.max_records = max_records
        self._lock = threading.RLock()
        self._records: list[dict] = []
        self.directory.mkdir(parents=True, exist_ok=True)
        self._load()

    def _index_path(self) -> Path:
        return self.directory / "index.json"

    def _image_path(self, record: dict) -> Path:
        return self.directory / f"{record['id']}.{record['ext']}"

    def _load(self) -> None:
        try:
            raw = json.loads(self._index_path().read_text(encoding="utf-8"))
        except (OSError, ValueError):
            return
        if not isinstance(raw, list):
            return
        kept = []
        for record in raw:
            if not isinstance(record, dict):
                continue
            record_id = record.get("id")
            ext = record.get("ext")
            if not isinstance(record_id, str) or not _ID_PATTERN.match(record_id):
                continue
            if ext not in ("jpg", "png"):
                continue
            if not self._image_path(record).is_file():
                continue
            kept.append(record)
        self._records = kept[: self.max_records]

    def _persist(self) -> None:
        temporary = self._index_path().with_suffix(".json.tmp")
        temporary.write_text(
            json.dumps(self._records, ensure_ascii=False, indent=2),
            encoding="utf-8",
        )
        temporary.replace(self._index_path())

    @staticmethod
    def _public(record: dict) -> dict:
        return {
            "id": record["id"],
            "violation_type": record.get("violation_type", ""),
            "location": record.get("location", ""),
            "note": record.get("note", ""),
            "captured_at": record.get("captured_at", ""),
            "received_at": record.get("received_at", 0),
            "content_type": record.get("content_type", "image/jpeg"),
            "size": record.get("size", 0),
            "image_url": f"/api/violations/{record['id']}/image",
        }

    def add(self, image: bytes, fields: dict | None = None) -> tuple[dict, bool]:
        """Store one snapshot. Returns (public record, duplicate)."""
        if not image:
            raise ValueError("缺少图片数据")
        if len(image) > self.max_image_bytes:
            raise ValueError("图片超过大小上限")
        content_type, ext = detect_image_type(image)
        fields = fields or {}
        clean = {
            name: _clean_text(fields.get(name), limit)
            for name, limit in _FIELD_LIMITS.items()
        }
        now_ms = int(time.time() * 1000)
        with self._lock:
            capture_id = clean["capture_id"]
            if capture_id:
                for existing in self._records:
                    if existing.get("capture_id") == capture_id:
                        return self._public(existing), True
            record_id = time.strftime("%Y%m%d%H%M%S") + "-" + uuid.uuid4().hex[:6]
            record = {
                "id": record_id,
                "ext": ext,
                "content_type": content_type,
                "size": len(image),
                "received_at": now_ms,
                "captured_at": _normalize_captured_at(fields.get("captured_at"), now_ms),
                **clean,
            }
            if not record["captured_at"]:
                record["captured_at"] = _iso_from_ms(now_ms)
            self._image_path(record).write_bytes(image)
            self._records.insert(0, record)
            evicted, self._records = self._records[self.max_records:], self._records[: self.max_records]
            for old in evicted:
                try:
                    self._image_path(old).unlink(missing_ok=True)
                except OSError:
                    pass
            try:
                self._persist()
            except OSError:
                # Keep the in-memory record; the next successful write retries the index.
                pass
            return self._public(record), False

    def list(self, limit: int = 12) -> list[dict]:
        limit = max(1, min(int(limit), self.max_records))
        with self._lock:
            return [self._public(record) for record in self._records[:limit]]

    def get_image(self, record_id: str) -> tuple[bytes, str]:
        if not isinstance(record_id, str) or not _ID_PATTERN.match(record_id):
            raise KeyError(record_id)
        with self._lock:
            for record in self._records:
                if record["id"] == record_id:
                    return self._image_path(record).read_bytes(), record["content_type"]
        raise KeyError(record_id)
