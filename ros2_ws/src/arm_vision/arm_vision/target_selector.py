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
    """Keep following one ByteTrack ID; pick a new one only after `lost_timeout`.

    If the tracker gives the same object a new ID (detection flicker), a track of the same
    class close to where the locked one was last seen takes over the lock at once.
    """

    def __init__(self, image_w: int, image_h: int, lost_timeout: float = 1.0,
                 handover_frac: float = 0.15):
        self.image_w = image_w
        self.image_h = image_h
        self.lost_timeout = lost_timeout
        self.handover_px = handover_frac * image_w
        self.locked_id: Optional[int] = None
        self._last: Optional[Track] = None
        self._last_seen: float = -1e9

    def reset(self) -> None:
        self.locked_id = None
        self._last = None
        self._last_seen = -1e9

    def _lock(self, t: Track, now: float) -> Track:
        self.locked_id = t.track_id
        self._last = t
        self._last_seen = now
        return t

    def _handover(self, tracks: List[Track]) -> Optional[Track]:
        if self._last is None:
            return None
        lim = self.handover_px + 0.5 * max(self._last.w, self._last.h)
        near = [t for t in tracks if t.cls_name == self._last.cls_name
                and ((t.cx - self._last.cx) ** 2 + (t.cy - self._last.cy) ** 2) ** 0.5 < lim]
        if not near:
            # moved far (picked up / camera jumped): if it is the only object of that class,
            # it is the same one -> take it now instead of waiting `lost_timeout`
            same_cls = [t for t in tracks if t.cls_name == self._last.cls_name]
            return same_cls[0] if len(same_cls) == 1 else None
        return min(near, key=lambda t: (t.cx - self._last.cx) ** 2 + (t.cy - self._last.cy) ** 2)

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
                    return self._lock(t, now)
            same = self._handover(tracks)
            if same is not None:
                return self._lock(same, now)  # same object, new tracker ID
            if now - self._last_seen < self.lost_timeout:
                return None  # temporarily lost, keep the lock
            self.locked_id = None

        if not tracks:
            return None
        return self._lock(max(tracks, key=self._score), now)
