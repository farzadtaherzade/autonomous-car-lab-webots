#!/usr/bin/env python3
"""Write post-run reports for one, several, or all logged runs.

    python tools/run_report.py                       # the run in logs/latest.txt
    python tools/run_report.py logs/<stamp>/          # one run
    python tools/run_report.py --all                 # backfill every run
    python tools/run_report.py --all --force         # also refresh live runs

The same report is written automatically by the controller when a run ends.
This tool exists for old runs and for re-generating a report after a change.
"""

from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "controllers" / "line_follower"))

import params as P           # noqa: E402
import report as report_lib  # noqa: E402

# اگر فایل دو هنوز در حال نوشتهشدن باشد، گزارش موقتی آن را رد میکنیم مگر
# اینکه کاربر --force بزند.
def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("runs", nargs="*", type=Path, help="run directories")
    parser.add_argument("--all", action="store_true", help="report every run under logs/")
    parser.add_argument("--force", action="store_true",
                        help="rewrite reports even if a run is still being written")
    args = parser.parse_args()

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
