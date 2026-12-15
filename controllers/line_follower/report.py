"""Post-run metrics report: speed, memory, detection and tracking in one place.

``summary.md`` is the controller's live report and stays untouched. This module
reads ``frames.jsonl`` *as a stream* and writes ``report.md`` + ``report.json``
into the same run directory. Streaming matters: one of the lab runs has over
500,000 records, and loading them all into a list of dicts costs hundreds of MB.

The writer is called from the controller in its ``finally`` block and can also
be run later with ``tools/run_report.py`` to backfill older runs. Every metric
that a run never recorded is reported as "not recorded" rather than fabricated.
"""

from __future__ import annotations

import json
from collections import defaultdict
from pathlib import Path

import numpy as np

import logger as logger_lib
import params as P

DETECTION_FIELDS = ("det_conf", "mask_px", "infer_ms")
MEMORY_FIELDS = ("rss_mb",)
SPEED_FIELDS = ("v_true", "speed", "vision_ms", "frame_ms")
TRACKING_FIELDS = ("lat_err_true_m", "lat_err_fit_m", "conf", "residual_m", "coverage")
STEERING_FIELDS = ("omega", "curvature")


def _values(records: dict[str, list], name: str) -> np.ndarray | None:
    values = records.get(name)
    if not values:
        return None
    out = np.asarray([v for v in values if v is not None and np.isfinite(v)], dtype=float)
    return out if len(out) else None


def _stats(values: np.ndarray | None, scale: float = 1.0) -> dict | None:
    if values is None or not len(values):
        return None
    return {
        "n": int(len(values)),
        "mean": round(float(np.mean(values)) * scale, 4),
        "median": round(float(np.median(values)) * scale, 4),
        "p05": round(float(np.percentile(values, 100 - P.REPORT["percentile"])) * scale, 4),
        "p95": round(float(np.percentile(values, P.REPORT["percentile"])) * scale, 4),
        "max": round(float(np.max(values)) * scale, 4),
    }


def iter_records(path: Path):
    """Yield one dict per usable line; a truncated final line is skipped."""
    # جریانخوانی بهجای بارگذاری کل فایل، گزارش دوهای طولانی را ممکن میسازد.
    with path.open(encoding="utf-8") as handle:
        for line in handle:
            if not line.strip():
                continue
            try:
                record = json.loads(line)
            except json.JSONDecodeError:
                continue
            if isinstance(record, dict):
                yield record


def _read_meta(run_dir: Path) -> dict:
    path = run_dir / "run.json"
    if not path.is_file():
        return {}
    try:
        return json.loads(path.read_text(encoding="utf-8"))
    except (json.JSONDecodeError, OSError):
        return {}


def _read_notes(run_dir: Path) -> dict:
    """``RunLogger.close`` puts end-of-run notes in summary.md, not run.json."""
    path = run_dir / "summary.md"
    if not path.is_file():
        return {}
    notes = {}
    inside = False
    for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
        if line.startswith("## Run notes"):
            inside = True
            continue
        if inside and line.startswith("## "):
            break
        if inside and line.startswith("- "):
            key, sep, value = line[2:].partition(": ")
            if sep:
                notes[key.strip()] = value.strip()
    return notes


def _breakdown(records: dict[str, list], course_length: float | None = None,
               segments: int = P.REPORT["segments"]) -> dict:
    progress = _values(records, "progress_m")
    laps = _values(records, "laps")
    if progress is None:
        return {}
    length = (float(course_length) if course_length else
              float(np.max(progress)) if len(progress) else 0.0)
    if length <= 0:
        return {}
    out = {}
    for part in ("pass", "segment"):
        buckets = defaultdict(list)
        for i in range(len(progress)):
            s = float(progress[i]) % length
            lap = int(laps[i]) if laps is not None and i < len(laps) else 0
            key = lap if part == "pass" else min(segments - 1, int(s / length * segments))
            buckets[key].append(i)
        summary = {}
        for key in sorted(buckets):
            idx = buckets[key]
            err = [abs(float(records["lat_err_true_m"][i])) for i in idx
                   if "lat_err_true_m" in records and records["lat_err_true_m"][i] is not None]
            speed = [float(records["speed"][i]) for i in idx
                     if "speed" in records and records["speed"][i] is not None]
            det = [float(records["det_conf"][i]) for i in idx
                   if "det_conf" in records and records["det_conf"][i] is not None]
            summary[str(key)] = {
                "steps": len(idx),
                "rms_cross_track_mm": round(float(np.sqrt(np.mean(np.square(err)))) * 1000, 2) if err else None,
                "mean_speed_mps": round(float(np.mean(speed)), 4) if speed else None,
                "detection_rate": (round(float(np.mean(
                    np.asarray(det) > P.REPORT["detection_cut"])), 4) if det else None),
            }
        out[part] = summary
    return out


def collect(run_dir: Path) -> dict:
    """Stream a run's frames.jsonl and compute all report metrics."""
    run_dir = Path(run_dir)
    records: dict[str, list] = {}
    path = run_dir / "frames.jsonl"
    if not path.is_file():
        raise SystemExit(f"no frames.jsonl in {run_dir}")
    for record in iter_records(path):
        for key, value in record.items():
            column = records.get(key)
            if column is None:
                column = []
                records[key] = column
            # Keep every value as-is; _values() drops None and non-finite entries.
            # Mixing numeric and missing values used to raise TypeError here.
            column.append(value)

    meta = _read_meta(run_dir)
    notes = _read_notes(run_dir)
    steps = len(records.get("step", []))
    speed = _values(records, "speed")
    v_true = _values(records, "v_true")
    vision = _values(records, "vision_ms")
    period = _values(records, "frame_ms")
    rss = _values(records, "rss_mb")
    lat_true = _values(records, "lat_err_true_m")
    lat_fit = _values(records, "lat_err_fit_m")
    conf = _values(records, "conf")
    omega = _values(records, "omega")
    curvature = _values(records, "curvature")
    det_conf = _values(records, "det_conf")
    mask_px = _values(records, "mask_px")
    infer = _values(records, "infer_ms")
    coverage = _values(records, "coverage")
    residual = _values(records, "residual_m")
    progress = _values(records, "progress_m")
    laps = _values(records, "laps")

    longest_lost = 0
    streak = 0
    if det_conf is not None:
        for value in det_conf:
            streak = streak + 1 if value <= P.REPORT["detection_cut"] else 0
            longest_lost = max(longest_lost, streak)

    memory = {
        "rss_mb": _stats(rss),
        "baseline_mb": None,
        "after_model_mb": None,
        "gpu_peak_mb": None,
        "model": None,
        "device": None,
    }
    for key in ("memory_baseline_mb", "memory_after_model_mb", "gpu_peak_mb"):
        value = meta.get(key)
        if value is not None:
            memory[{"memory_baseline_mb": "baseline_mb", "memory_after_model_mb": "after_model_mb",
                    "gpu_peak_mb": "gpu_peak_mb"}[key]] = value
    for key in ("model", "device", "model_hash", "warm_up_ms"):
        if meta.get(key) is not None:
            memory[key] = meta[key]

    metrics = {
        "run": {
            "directory": run_dir.name,
            "steps": steps,
            "sim_time_s": round(float(records["t"][-1]), 3) if records.get("t") else None,
            "detector": meta.get("detector", "classical"),
            **{key: meta.get(key) for key in (
                "controller", "implementation", "algorithm", "detector_runtime",
                "image_processing", "world_name", "timestep_ms", "course_length_m",
            )},
            "stop_reason": notes.get("stop reason"),
            "passes": notes.get("passes"),
            "arena_excursions": notes.get("arena excursions"),
            "source_hash": meta.get("source_hash"),
        },
        "speed": {
            "measured_mps": _stats(v_true),
            "commanded_mps": _stats(speed),
            "vision_ms": _stats(vision),
            "enhancement_ms": _stats(_values(records, "enhance_ms")),
            "control_period_ms": _stats(period),
            "control_hz": round(1000.0 / float(np.mean(period)), 2)
            if period is not None and np.mean(period) > 0 else None,
            "vision_fps": round(1000.0 / float(np.mean(vision)), 2)
            if vision is not None and np.mean(vision) > 0 else None,
        },
        "memory": memory,
        "detection": {
            "detection_cut": P.REPORT["detection_cut"],
            "detection_rate": (round(float(np.mean(det_conf > P.REPORT["detection_cut"])), 4)
                               if det_conf is not None else None),
            "det_conf": _stats(det_conf),
            "mask_px": _stats(mask_px),
            "inference_ms": _stats(infer),
            "confidence": _stats(conf),
            "coverage": _stats(coverage),
            "residual_mm": _stats(residual, 1000.0),
            "longest_lost_streak": longest_lost if det_conf is not None else None,
        },
        "tracking": {
            "cross_track_mm": _stats(np.abs(lat_true) * 1000.0 if lat_true is not None else None),
            "rms_cross_track_mm": round(float(np.sqrt(np.mean(np.square(lat_true))) * 1000), 3)
            if lat_true is not None else None,
            "fit_minus_true_mm": _stats((lat_fit - lat_true) * 1000.0
                                        if lat_fit is not None and lat_true is not None else None),
            "distance_m": round(float(np.max(progress)), 3) if progress is not None else None,
            "laps": int(np.max(laps)) if laps is not None else None,
        },
        "steering": {
            "abs_yaw_rate_rad_s": _stats(np.abs(omega) if omega is not None else None),
            "curvature": _stats(curvature),
            "yaw_saturation_share": (round(float(np.mean(
                np.abs(omega) >= P.REPORT["yaw_saturation"])), 4)
                if omega is not None else None),
        },
    }
    metrics["breakdown"] = _breakdown(records, meta.get("course_length_m"))
    if "live_tuning_events" in meta:
        metrics["live_tuning_events"] = meta["live_tuning_events"]
    return metrics


# -- markdown ---------------------------------------------------------------

def _fmt_stat(stat: dict | None, unit: str = "") -> str:
    if stat is None:
        return "not recorded"
    return (f"mean {stat['mean']:.3f}{unit} · median {stat['median']:.3f}{unit} · "
            f"p95 {stat['p95']:.3f}{unit} · max {stat['max']:.3f}{unit} "
            f"(n={stat['n']:,})")


def render(metrics: dict) -> str:
    run, speed = metrics["run"], metrics["speed"]
    mem, det = metrics["memory"], metrics["detection"]
    track, steer = metrics["tracking"], metrics["steering"]

    rate = (f"{det['detection_rate'] * 100:.1f} %"
            if det["detection_rate"] is not None else "not recorded")
    saturation = (f"{steer['yaw_saturation_share'] * 100:.1f} %"
                  if steer["yaw_saturation_share"] is not None else "not recorded")
    lines = [f"# Run report - {run['directory']}", ""]
    lines += [
        "## Run", "",
        f"- steps: {run['steps']:,} · sim time: {run['sim_time_s']} s",
        f"- implementation: {run['implementation'] or 'not recorded'} · "
        f"controller: {run['controller'] or 'not recorded'}",
        f"- detector: `{run['detector']}` · source hash: `{run['source_hash']}`",
        f"- algorithm: {run['algorithm'] or 'not recorded'} · "
        f"runtime: {run['detector_runtime'] or 'not recorded'}",
        f"- image processing: {run['image_processing'] or 'not recorded'}",
        f"- stop reason: {run['stop_reason'] or 'not recorded'} · "
        f"passes: {run['passes'] if run['passes'] is not None else 'not recorded'} · "
        f"excursions: {run['arena_excursions'] if run['arena_excursions'] is not None else 'not recorded'}",
        "",
        "## Speed", "",
        f"- measured (Supervisor pose delta): {_fmt_stat(speed['measured_mps'], ' m/s')}",
        f"- commanded: {_fmt_stat(speed['commanded_mps'], ' m/s')}",
        f"- vision latency: {_fmt_stat(speed['vision_ms'], ' ms')}",
        f"- image enhancement latency: {_fmt_stat(speed['enhancement_ms'], ' ms')}",
        f"- control period: {_fmt_stat(speed['control_period_ms'], ' ms')} · "
        f"control rate: {speed['control_hz']} Hz · vision rate: {speed['vision_fps']} fps",
        "",
        "## Memory", "",
        f"- process RSS: {_fmt_stat(mem['rss_mb'], ' MB')}",
        f"- baseline before model load: {mem['baseline_mb'] if mem['baseline_mb'] is not None else 'not recorded'} MB",
        f"- after model load: {mem['after_model_mb'] if mem['after_model_mb'] is not None else 'not recorded'} MB",
        f"- GPU peak allocated: {mem['gpu_peak_mb'] if mem['gpu_peak_mb'] is not None else 'not recorded'} MB",
        f"- model: {mem.get('model') or 'not recorded'} · "
        f"device: {mem.get('device') or 'not recorded'} · "
        f"warm-up: {mem.get('warm_up_ms') if mem.get('warm_up_ms') is not None else 'not recorded'} ms",
        "",
        "## Detection", "",
        f"- YOLO detection rate (> {det['detection_cut']:g} confidence): {rate}",
        f"- longest streak without a line: {det['longest_lost_streak'] if det['longest_lost_streak'] is not None else 'not recorded'} frames",
        f"- detection confidence: {_fmt_stat(det['det_conf'])}",
        f"- mask pixels: {_fmt_stat(det['mask_px'], ' px')}",
        f"- inference latency: {_fmt_stat(det['inference_ms'], ' ms')}",
        f"- fit confidence / coverage: {_fmt_stat(det['confidence'])} / {_fmt_stat(det['coverage'])}",
        f"- fit residual: {_fmt_stat(det['residual_mm'], ' mm')}",
        "",
        "## Tracking (ground truth)", "",
        f"- RMS cross-track error: {track['rms_cross_track_mm'] if track['rms_cross_track_mm'] is not None else 'not recorded'} mm",
        f"- |cross-track|: {_fmt_stat(track['cross_track_mm'], ' mm')}",
        f"- fit minus truth: {_fmt_stat(track['fit_minus_true_mm'], ' mm')}",
        f"- distance logged: {track['distance_m'] if track['distance_m'] is not None else 'not recorded'} m · "
        f"passes: {track['laps'] if track['laps'] is not None else 'not recorded'}",
        "",
        "## Steering", "",
        f"- |yaw rate|: {_fmt_stat(steer['abs_yaw_rate_rad_s'], ' rad/s')}",
        f"- curvature: {_fmt_stat(steer['curvature'], ' 1/m')}",
        f"- share of steps at the yaw-rate limit: {saturation}",
        "",
        "## Segments", "",
    ]
    if metrics.get("breakdown"):
        lines += [f"- `{kind} {key}`: {value['steps']:,} steps · "
                  f"RMS {value['rms_cross_track_mm']} mm · "
                  f"speed {value['mean_speed_mps']} m/s · "
                  f"detection {value['detection_rate']}"
                  for kind, groups in metrics["breakdown"].items()
                  for key, value in groups.items()]
    else:
        lines.append("- no progress data recorded")
    lines.append("")
    if "live_tuning_events" in metrics:
        lines += ["## Live tuning", ""]
        events = metrics["live_tuning_events"]
        if events:
            lines += ["| Step | Sim time (s) | Speed cap (m/s) | Look-ahead limit (m) |",
                      "| ---: | ---: | ---: | ---: |"]
            lines += [f"| {event['step']} | {event['sim_time_s']:.3f} | "
                      f"{event['speed_max_mps']:.2f} | {event['lookahead_max_m']:.2f} |"
                      for event in events]
        else:
            lines.append("The settings stayed at their starting values.")
        lines.append("")
    return "\n".join(lines)


def write(run_dir: Path) -> tuple[Path, Path]:
    """Write report.md and report.json; returns both paths."""
    run_dir = Path(run_dir)
    metrics = collect(run_dir)
    json_path = run_dir / "report.json"
    md_path = run_dir / "report.md"
    json_path.write_text(json.dumps(metrics, indent=2, ensure_ascii=False), encoding="utf-8")
    md_path.write_text(render(metrics), encoding="utf-8")
    return md_path, json_path


def main(run_dir: Path) -> int:
    md, js = write(run_dir)
    print(f"report: {md}")
    print(f"data:   {js}")
    return 0
