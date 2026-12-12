"""Ground truth from the generated centreline: progress and cross-track error.

The polyline comes from ``worlds/test_track.path.json``, written by
``tools/build_world.py``, so the map definition and the metric can never drift.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np


class Course:
    def __init__(self, points, course_length: float | None = None,
                 start: dict | None = None):
        self.points = np.asarray(points, dtype=np.float64)
        if len(self.points) < 2:
            raise ValueError("course needs at least two points")
        delta = np.diff(self.points, axis=0)
        self.seg_len = np.linalg.norm(delta, axis=1)
        self.seg_dir = delta / self.seg_len[:, None]
        self.cum = np.concatenate([[0.0], np.cumsum(self.seg_len)])
        self.length = float(course_length if course_length is not None else self.cum[-1])
        self.start = start or {}

    @classmethod
    def from_json(cls, path: Path) -> "Course":
        data = json.loads(Path(path).read_text(encoding="utf-8"))
        return cls(data["points"], data.get("course_length_m"), data.get("start"))

    def project(self, x: float, z: float) -> dict:
        """Nearest point on the course: arc length, signed offset, distance.

        ``lateral`` is positive when the car sits to the right of the direction
        of travel, matching the controller's convention (+z is right).
        """
        # بررسی بی دررو: انحراف مثبت یعنی ماشین سمت راست خط است، نه برعکس.
        p = np.array([x, z], dtype=np.float64)
        rel = p[None, :] - self.points[:-1]                      # (n, 2)
        t = np.clip((rel * self.seg_dir).sum(axis=1) / self.seg_len, 0.0, 1.0)
        closest = self.points[:-1] + self.seg_dir * (t * self.seg_len)[:, None]
        off = p[None, :] - closest
        dist = np.linalg.norm(off, axis=1)
        i = int(np.argmin(dist))
        right = np.array([-self.seg_dir[i, 1], self.seg_dir[i, 0]])
        lateral = float(off[i] @ right)
        s = float(self.cum[i] + t[i] * self.seg_len[i])
        return {
            "s": s,
            "lateral": lateral,
            "distance": float(dist[i]),
            "fraction": s / self.length if self.length else 0.0,
        }
