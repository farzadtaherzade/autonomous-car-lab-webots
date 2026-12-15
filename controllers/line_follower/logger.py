"""Run logging for the lab: one JSON line per control step, one report per run.

Artifacts written under ``logs/<utc-stamp>/``:

    run.json      parameters, world, device list, calibration, start/end time
    frames.jsonl  one record per control step (see FIELDS below)
    summary.md    human-readable report: laps, tracking RMS, vision latency
    frames/       annotated PNGs every N steps (only with --debug-frames)

Nothing here is allowed to kill the drive loop: write failures are counted and
reported in the summary *and* on stderr, never silently dropped.
"""

from __future__ import annotations

import json
import math
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import numpy as np

import params as P  # noqa: E402

FIELDS = [
    "step", "t", "conf", "n_points", "residual_m", "lat_err_fit_m",
    "lat_err_true_m", "curvature", "omega", "speed", "v_left", "v_right",
    "vision_ms", "frame_ms", "progress_m", "laps", "mu_dark", "mu_light",
    "x", "z", "yaw", "coverage", "det_conf", "mask_px", "infer_ms",
    "rss_mb", "cpu_percent", "cpu_s", "cap", "lookahead_limit", "lookahead_m", "v_true", "enhance_ms", "clahe_delta", "sharpness",
]


def _pct(values, q):
    return float(np.percentile(values, q)) if len(values) else float("nan")


def _table(mapping, indent="|  |  |\n|---|---|"):
    rows = [indent]
    for key, value in mapping.items():
        if isinstance(value, dict):
            for sub, sub_value in value.items():
                rows.append(f"| `{key}.{sub}` | {sub_value} |")
        else:
            rows.append(f"| `{key}` | {value} |")
    return "\n".join(rows)


class RunLogger:
    def __init__(self, root: Path, params: dict, meta: dict, tag: str = "",
                 debug_frames: bool = False, flush_every: int = P.LOGGING["flush_every"]):
        self.stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
        name = f"{self.stamp}_{tag}" if tag else self.stamp
        self.dir = Path(root) / name
        self.dir.mkdir(parents=True, exist_ok=True)
        (self.dir / "frames").mkdir(exist_ok=True)
        self.debug_frames = debug_frames
        self.flush_every = int(flush_every)
        # Records live on disk, not in RAM: one lab run has over 500,000 steps
        # and holding every dict made the logger itself the main memory cost.
        self.steps = 0
        self.errors: list[str] = []
        self.started = time.time()
        self.meta = dict(meta)
        self.meta["started_utc"] = self.stamp
        self.meta["params"] = params
        self.meta["artifacts"] = ["run.json", "frames.jsonl", "summary.md",
                                  "report.md", "report.json"]
        (self.dir / "run.json").write_text(json.dumps(self.meta, indent=2, default=str),
                                           encoding="utf-8")
        self._jsonl = (self.dir / "frames.jsonl").open("w", encoding="utf-8")
        (Path(root) / "latest.txt").write_text(name, encoding="utf-8")

    # -- per step -----------------------------------------------------------
    # هر رکورد بلافاصله روی دیسک نوشته میشود؛ نگهداری همهی رکوردها در حافظه
    # باعث رشد شدید RAM در دوهای طولانی میشد.
    def step(self, record: dict) -> None:
        self.steps += 1
        try:
            self._jsonl.write(json.dumps(record, default=str) + "\n")
            if self.steps % self.flush_every == 0:
                self._jsonl.flush()
        except Exception as exc:                      # disk full, handle closed, ...
            message = f"jsonl write failed at step {record.get('step')}: {exc!r}"
            self.errors.append(message)
            print(f"[logger] {message}", file=sys.stderr)

    def frame_dir(self) -> Path:
        return self.dir / "frames"

    # -- report -------------------------------------------------------------
    def _read_records(self):
        """Replay frames.jsonl for the summary; the run itself stays bounded."""
        # در پایان دو عبارت را دوباره از فایل میخوانیم تا حافظه مصرف نشود.
        with (self.dir / "frames.jsonl").open(encoding="utf-8") as handle:
            for line in handle:
                try:
                    yield json.loads(line)
                except json.JSONDecodeError:
                    continue

    def close(self, extra: dict | None = None) -> tuple[Path, dict]:
        extra = extra or {}
        try:
            self._jsonl.flush()
            self._jsonl.close()
        except Exception as exc:
            self.errors.append(f"close failed: {exc!r}")

        rec = list(self._read_records())
        conf = np.array([r.get("conf", 0.0) for r in rec], dtype=float)
        vision = np.array([r.get("vision_ms", 0.0) for r in rec], dtype=float)
        frames = np.array([r.get("frame_ms", 0.0) for r in rec], dtype=float)
        lat_fit = np.array([r.get("lat_err_fit_m", 0.0) for r in rec], dtype=float)
        lat_true = np.array([r.get("lat_err_true_m", 0.0) for r in rec], dtype=float)
        speed = np.array([r.get("speed", 0.0) for r in rec], dtype=float)
        omega = np.array([r.get("omega", 0.0) for r in rec], dtype=float)
        laps = int(rec[-1].get("laps", 0)) if rec else 0
        progress = float(rec[-1].get("progress_m", 0.0)) if rec else 0.0
        sim_time = float(rec[-1].get("t", 0.0)) if rec else 0.0
        wall = time.time() - self.started

        tracking_rms = float(math.sqrt(float(np.mean(lat_true ** 2)))) if len(lat_true) else float("nan")
        tracking_p95 = (float(np.percentile(np.abs(lat_true), P.REPORT["percentile"]))
                        if len(lat_true) else float("nan"))
        off_line = float(np.mean(np.abs(lat_true) > 0.10) * 100.0) if len(lat_true) else float("nan")

        lines = []
        lines.append(f"# Line follower run {self.stamp}\n")
        lines.append("## What ran\n")
        lines.append(f"- world: `{self.meta.get('world', '?')}`")
        lines.append(f"- controller: `{self.meta.get('controller', '?')}`")
        lines.append(f"- devices: {', '.join(self.meta.get('devices', []))}")
        lines.append(f"- steps: {len(rec)} · sim time {sim_time:.1f} s · wall {wall:.1f} s")
        lines.append(f"- course length: {self.meta.get('course_length_m', '?')} m\n")

        lines.append("## Drive\n")
        lines.append(f"- completed passes: **{laps}** · distance logged: {progress:.1f} m")
        lines.append(f"- mean speed: {float(np.mean(speed)) if len(speed) else 0:.3f} m/s "
                     f"(peak {float(np.max(speed)) if len(speed) else 0:.3f})")
        lines.append(f"- mean |yaw rate|: {float(np.mean(np.abs(omega))) if len(omega) else 0:.3f} rad/s\n")

        lines.append("## Tracking (ground truth, Supervisor)\n")
        lines.append(f"- RMS cross-track error: **{tracking_rms * 1000:.1f} mm**")
        lines.append(f"- p95 |cross-track|: {tracking_p95 * 1000:.1f} mm")
        lines.append(f"- share of steps beyond 100 mm: {off_line:.1f} %")
        if len(lat_fit):
            lines.append(f"- mean |line offset seen by the model|: {float(np.mean(np.abs(lat_fit))) * 1000:.1f} mm")
        lines.append("")

        lines.append("## Vision\n")
        lines.append(f"- mean confidence: {float(np.mean(conf)) if len(conf) else 0:.3f} "
                     f"(min {float(np.min(conf)) if len(conf) else 0:.3f})")
        lines.append(f"- latency per frame: mean {float(np.mean(vision)) if len(vision) else 0:.2f} ms · "
                     f"p95 {_pct(vision, P.REPORT['percentile']):.2f} ms · "
                     f"max {float(np.max(vision)) if len(vision) else 0:.2f} ms")
        lines.append(f"- control period: mean {float(np.mean(frames)) if len(frames) else 0:.2f} ms "
                     f"(effective {1000.0 / max(float(np.mean(frames)), 1e-6) if len(frames) else 0:.0f} Hz)")
        lines.append("- per-frame model parameters and the whole steering chain are in `frames.jsonl`\n")

        if extra:
            lines.append("## Run notes\n")
            for key, value in extra.items():
                lines.append(f"- {key}: {value}")
            lines.append("")

        if self.errors:
            lines.append("## Logging errors\n")
            for message in self.errors[:P.REPORT["max_logged_errors"]]:
                lines.append(f"- {message}")
            lines.append("")

        lines.append("## Parameters in effect\n")
        lines.append(_table(self.meta.get("params", {})))
        lines.append("")

        summary = self.dir / "summary.md"
        summary.write_text("\n".join(lines) + "\n", encoding="utf-8")

        stats = {
            "steps": len(rec),
            "laps": laps,
            "distance_m": progress,
            "sim_time_s": sim_time,
            "wall_time_s": round(wall, 2),
            "tracking_rms_mm": round(tracking_rms * 1000, 2) if tracking_rms == tracking_rms else None,
            "tracking_p95_mm": round(tracking_p95 * 1000, 2) if tracking_p95 == tracking_p95 else None,
            "mean_confidence": round(float(np.mean(conf)), 4) if len(conf) else None,
            "vision_ms_mean": round(float(np.mean(vision)), 3) if len(vision) else None,
            "vision_ms_p95": round(_pct(vision, P.REPORT["percentile"]), 3) if len(vision) else None,
            "logging_errors": len(self.errors),
            "summary": str(summary),
        }
        if self.errors:
            print(f"[logger] {len(self.errors)} logging errors, see {summary}", file=sys.stderr)
        return summary, stats
