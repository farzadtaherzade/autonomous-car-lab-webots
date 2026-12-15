#!/usr/bin/env python3
"""Write post-run reports for one, several, or all logged runs.

    python tools/run_report.py                       # the run in logs/latest.txt
    python tools/run_report.py logs/<stamp>/          # one run
    python tools/run_report.py --all                 # backfill every run
    python tools/run_report.py --all --force         # also refresh live runs
    python tools/run_report.py --compare logs/<run-a> logs/<run-b>

The same report is written automatically by the controller when a run ends.
This tool exists for old runs and for re-generating a report after a change.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "controllers" / "line_follower"))

import params as P           # noqa: E402
import report as report_lib  # noqa: E402


def compare_runs(paths: list[Path]) -> None:
    """Compare two saved reports without recalculating metrics with today's settings."""
    reports = []
    for path in paths:
        report_path = path / "report.json"
        try:
            reports.append(json.loads(report_path.read_text(encoding="utf-8")))
        except (OSError, ValueError) as exc:
            raise SystemExit(f"Cannot read {report_path}: {exc}") from exc

    def cell(value) -> str:
        if value is None:
            return "n/a"
        return str(value).replace("|", r"\|").replace("\n", " ")

    def value(report: dict, keys: tuple[str, ...]):
        for key in keys:
            if not isinstance(report, dict):
                return None
            report = report.get(key)
        return report

    rows = (
        ("Implementation", "run.implementation"),
        ("Algorithm", "run.algorithm"),
        ("Detector", "run.detector"),
        ("Detector runtime", "run.detector_runtime"),
        ("Image processing", "run.image_processing"),
        ("World", "run.world_name"),
        ("Step size (ms)", "run.timestep_ms"),
        ("Course length (m)", "run.course_length_m"),
        ("Logged frames", "run.steps"),
        ("Stop reason", "run.stop_reason"),
        ("Model", "memory.model"),
        ("Device", "memory.device"),
        ("Mean vision latency (ms)", "speed.vision_ms.mean"),
        ("Mean enhancement latency (ms)", "speed.enhancement_ms.mean"),
        ("Mean YOLO inference latency (ms)", "detection.inference_ms.mean"),
        ("YOLO detection rate (fraction)", "detection.detection_rate"),
        ("YOLO detection threshold", "detection.detection_cut"),
        ("Mean fit confidence", "detection.confidence.mean"),
        ("Mean measured speed (m/s)", "speed.measured_mps.mean"),
        ("RMS cross-track error (mm)", "tracking.rms_cross_track_mm"),
        ("Mean RSS (MB)", "memory.rss_mb.mean"),
    )
    print("# Run comparison\n")
    print(f"| Metric | {cell(paths[0].name)} | {cell(paths[1].name)} | B - A |")
    print("| --- | --- | --- | --- |")
    for label, key in rows:
        a, b = [value(report, tuple(key.split("."))) for report in reports]
        delta = f"{b - a:+.4g}" if all(isinstance(x, (int, float)) for x in (a, b)) else ""
        print(f"| {label} | {cell(a)} | {cell(b)} | {delta} |")
    print("\nn/a means the run did not record that metric.")

    changed = []
    for name in ("detector", "timestep_ms", "course_length_m", "steps"):
        a, b = [value(report, ("run", name)) for report in reports]
        if a is not None and b is not None and a != b:
            changed.append(name)
    if changed:
        print(f"Runs differ in {', '.join(changed)}. Those differences can affect the metrics.")
    print("For a controller comparison, use the same course, detector, model settings and step limit.")


# اگر فایل دو هنوز در حال نوشتهشدن باشد، گزارش موقتی آن را رد میکنیم مگر
# اینکه کاربر --force بزند.
def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="*", type=Path, help="run directories")
    parser.add_argument("--all", action="store_true", help="report every run under logs/")
    parser.add_argument("--force", action="store_true",
                        help="rewrite reports even if a run is still being written")
    parser.add_argument("--compare", nargs=2, type=Path, metavar=("RUN_A", "RUN_B"),
                        help="print a side-by-side comparison of two saved reports")
    args = parser.parse_args()

    if args.compare:
        if args.runs or args.all or args.force:
            parser.error("--compare takes two run directories and no other report options")
        compare_runs(args.compare)
        return 0

    logs = P.PATHS["log_root"]
    runs = list(args.runs)
    if args.all:
        runs = sorted(p for p in logs.iterdir() if p.is_dir() and (p / "frames.jsonl").is_file())
    elif not runs:
        latest = P.PATHS["latest_txt"]
        if not latest.is_file():
            raise SystemExit("no runs found: logs/latest.txt is missing")
        name = latest.read_text(encoding="utf-8").strip()
        runs = [logs / name]

    failed = 0
    for run in runs:
        if not (run / "frames.jsonl").is_file():
            print(f"skip {run.name}: no frames.jsonl", file=sys.stderr)
            failed += 1
            continue
        if (not args.force
                and time.time() - (run / "frames.jsonl").stat().st_mtime
                < P.REPORT["freshness_s"]):
            print(f"skip {run.name}: frames.jsonl was written in the last 10 s "
                  "(use --force to report anyway)", file=sys.stderr)
            continue
        try:
            md, _js = report_lib.write(run)
            print(f"{run.name}: {md}")
        except Exception as exc:
            print(f"{run.name}: FAILED: {exc!r}", file=sys.stderr)
            failed += 1
    return 1 if failed else 0


if __name__ == "__main__":
    raise SystemExit(main())
