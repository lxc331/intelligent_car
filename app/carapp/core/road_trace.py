"""Bounded sandbox command history. No file I/O in the driving callback."""
from collections import deque
import json
import math
import time


class RoadTrace:
    max_bytes = 1024 * 1024

    def __init__(self, root):
        self.path = root / 'road_trace.jsonl'
        self.pending = deque(maxlen=32)
        self.pursuit = None
        self._stop = None

    def stop(self, reason, detail=''):
        """Record a transition once, not every time a hold sends zero."""
        key = (reason, detail)
        if self._stop != key:
            self.pending.append(dict(t=time.time(), reason=reason, detail=detail[:200],
                                     sent=(0., 0.)))
            self._stop = key
        self.pursuit = None

    def sample(self, now, pose, index, road, command, sent, limit):
        self._stop = None
        if pose is None or not all(map(math.isfinite, pose[:3])):
            reason, pose = 'no_pose', None
        elif road.error is not None and not road.tracking:
            reason = 'align'
        elif not command[0]:
            reason = 'rotate' if command[2] else 'upstream_zero'
        elif road.curve_limit is not None:
            reason = 'curvature'
        else:
            reason = 'follow'
        raw = self.pursuit
        self.pending.append(dict(
            t=time.time(), reason=reason, index=index, pose=pose,
            error_deg=math.degrees(road.error) if road.error is not None else None,
            preview=road.lookahead, curve_cap=road.curve_limit, speed_cap=limit,
            pursuit=raw[1:] if raw and now - raw[0] < .35 else None,
            smoothed=(command[0], command[2]), sent=(sent[0], sent[2])))

    def flush(self):
        """Batch with state writes, keeping only the current and previous file."""
        if not self.pending:
            return
        try:
            data = ''.join(json.dumps(row, ensure_ascii=False, allow_nan=False,
                                      separators=(',', ':')) + '\n' for row in self.pending).encode()
            if self.path.exists() and self.path.stat().st_size + len(data) > self.max_bytes:
                self.path.replace(self.path.with_suffix('.jsonl.1'))
            with self.path.open('ab') as stream:
                stream.write(data)
        except (OSError, ValueError, TypeError):
            pass  # Never let diagnostics revoke a goal or delay the next command retry.
        finally:
            self.pending.clear()
