"""Pure-python target locking logic (no ROS / ultralytics imports, unit-testable)."""
from dataclasses import dataclass
from typing import List, Optional


@dataclass
class Track:
    track_id: int
    cls_name: str
    conf: float
    cx: float
    cy: float
    w: float
    h: float


class TargetSelector:
    """Keep following one ByteTrack ID; pick a new one only after `lost_timeout`."""

    def __init__(self, image_w: int, image_h: int, lost_timeout: float = 1.0):
        self.image_w = image_w
        self.image_h = image_h
        self.lost_timeout = lost_timeout
        self.locked_id: Optional[int] = None
        self._last_seen: float = -1e9

    def reset(self) -> None:
        self.locked_id = None
        self._last_seen = -1e9

    def _score(self, t: Track) -> float:
        # prefer confident, large, centred detections
        dx = (t.cx - self.image_w / 2) / self.image_w
        dy = (t.cy - self.image_h / 2) / self.image_h
        area = (t.w * t.h) / (self.image_w * self.image_h)
        return t.conf + 2.0 * area - (dx * dx + dy * dy)

    def update(self, tracks: List[Track], now: float) -> Optional[Track]:
        if self.locked_id is not None:
            for t in tracks:
                if t.track_id == self.locked_id:
                    self._last_seen = now
                    return t
            if now - self._last_seen < self.lost_timeout:
                return None  # temporarily lost, keep the lock
            self.locked_id = None

        if not tracks:
            return None
        best = max(tracks, key=self._score)
        self.locked_id = best.track_id
        self._last_seen = now
        return best
