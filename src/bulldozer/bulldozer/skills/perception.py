"""Single-target tracking on top of per-frame detections (no ML tracker needed)."""
from collections import deque


class TargetTracker:
    """Locks onto one target and follows it frame to frame by nearest center.

    Acquire: a candidate must be detected in ``acquire_hits`` of the last
    ``acquire_window`` frames, each within ``gate`` of the previous sighting.
    Tracking: the detection nearest the last position (within ``gate``) wins.
    If the target has not been matched for ``regate_s`` (e.g. it jumped during a
    turn), the gate is dropped and the best-scoring detection is taken.
    Positions are smoothed with an exponential moving average.
    """

    def __init__(self, gate=0.25, smoothing=0.6, acquire_hits=3, acquire_window=5, regate_s=0.25):
        self.gate = gate
        self.regate_s = regate_s
        self.smoothing = smoothing
        self.acquire_hits = acquire_hits
        self.history = deque(maxlen=acquire_window)
        self.locked = False
        self.box = None            # smoothed (x1, y1, x2, y2)
        self.score = 0.0
        self.last_seen = None      # frame stamp of the latest sighting
        self.last_sequence = None
        self._replace_next = True

    def reset_smoothing(self):
        """Next sighting replaces the smoothed box instead of blending (use after turning)."""
        self._replace_next = True

    @property
    def center_x(self):
        return None if self.box is None else (self.box[0] + self.box[2]) / 2

    @property
    def bottom(self):
        return None if self.box is None else self.box[3]

    def update(self, frame):
        """Feed a frame; repeated frames (same sequence) are ignored. Returns True if new."""
        if frame is None or frame.sequence == self.last_sequence:
            return False
        self.last_sequence = frame.sequence
        regate = self.locked and self.last_seen is not None and frame.stamp - self.last_seen > self.regate_s
        match = self._match(frame.detections, regate)
        if not self.locked:
            self.history.append(match is not None)
            if match is None:
                if not any(self.history):
                    self.box = None
                return True
            self._apply(match, frame.stamp)
            if sum(self.history) >= self.acquire_hits:
                self.locked = True
            return True
        if match is not None:
            self._apply(match, frame.stamp)
        return True

    def _match(self, detections, regate=False):
        if not detections:
            return None
        if self.box is None or regate:
            return max(detections, key=lambda d: d.score)
        cx = self.center_x
        cy = (self.box[1] + self.box[3]) / 2
        def distance(d):
            return ((d.center_x - cx) ** 2 + ((d.y1 + d.y2) / 2 - cy) ** 2) ** .5
        best = min(detections, key=distance)
        return best if distance(best) <= self.gate else None

    def _apply(self, d, stamp):
        new = (d.x1, d.y1, d.x2, d.y2)
        if self.box is None or self._replace_next:
            self.box = new
            self._replace_next = False
        else:
            a = self.smoothing
            self.box = tuple(a * n + (1 - a) * o for n, o in zip(new, self.box))
        self.score = d.score
        self.last_seen = stamp
