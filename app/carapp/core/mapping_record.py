"""PC-only evidence for mapping; records never write camera video to the car."""
import json
import os
import threading
import time
from pathlib import Path


class MappingRecord:
    def __init__(self, folder, camera, vehicle):
        self.folder = Path(folder)
        self.folder.mkdir(parents=True, exist_ok=True)
        self.camera = camera
        self.owned = bool(camera and not camera.recording)
        self.video = camera.start_record(str(self.folder)) if self.owned else getattr(camera, "record_path", None)
        self.report = dict(vehicle=vehicle, video=self.video, events=[], remote_writes=[],
                           car_source_changes=[], note="录像和关键帧直接存电脑；车端仅临时运行文件和地图数据。")
        # 界面线程与功能页的后台线程都可能记录事件；同一个 .tmp 被两个线程
        # 同时写或改名会抛 PermissionError，上层会把它当成“证据丢失”而停车。
        self._lock = threading.RLock()
        try:
            self.event("建图操作记录开始")
        except OSError:
            if self.owned:
                camera.stop_record()
            raise

    def event(self, text, **details):
        with self._lock:
            self.report["events"].append(dict(time=time.time(), text=text, **details))
            paths = details.get("remote_paths") or []
            self.report["remote_writes"].extend(p for p in paths if p not in self.report["remote_writes"])
            self.flush()

    def flush(self):
        with self._lock:
            # Windows may briefly reject os.replace when antivirus/indexing
            # opens the freshly written file. Unique names also cover multiple
            # record instances in one process.
            temporary = self.folder / (
                "操作记录.json.%d.%d.%d.tmp" %
                (os.getpid(), threading.get_ident(), time.monotonic_ns()))
            try:
                temporary.write_text(
                    json.dumps(self.report, ensure_ascii=False, indent=2),
                    encoding="utf-8")
                for attempt in range(6):
                    try:
                        os.replace(temporary, self.folder / "操作记录.json")
                        break
                    except PermissionError:
                        if attempt == 5:
                            raise
                        time.sleep(.02 * (attempt + 1))
            finally:
                try:
                    temporary.unlink()
                except FileNotFoundError:
                    pass
                except OSError:
                    # The final PermissionError above remains the actionable
                    # error; a cleanup failure must not hide it.
                    pass

    def frame(self, label, frame):
        if frame:
            _, payload, mode = frame
            (self.folder / (label + (".jpg" if mode == "jpeg" else ".png"))).write_bytes(payload)

    def finish(self):
        # A later manual recording belongs to its initiator, not this session.
        if self.owned and self.camera and self.camera.record_path == self.video:
            self.camera.stop_record()
        self.event("建图操作记录结束")
