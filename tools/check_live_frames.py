#!/usr/bin/env python3
"""Sim-to-real gate: run the trained model on captured simulator frames.

    python tools/check_live_frames.py logs/probe/poses

For every captured PNG the tool renders the line mask the world geometry says
should be there, runs YOLO on the real frame, and reports detection rate, mask
IoU and the difference between the YOLO and classical fitted lateral offsets.
Overlays are written next to the captures. Passing needs >= 90% detection and
a median difference below 20 mm (the classical fit is accurate on these frames).
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "controllers" / "line_follower"))

import make_synth_data as synth            # noqa: E402
import params as P                          # noqa: E402

# آستانههای قبول/رد مدل از .env خوانده میشوند تا سیاست آزمایش تغییرناپذیر بماند.
import perception as perception_lib         # noqa: E402
import yolo_perception                      # noqa: E402
from track import Course                    # noqa: E402

PATH_JSON = P.PATHS["path_json"]


def track_yaw(course: Course, s: float) -> float:
    i = int(np.clip(np.searchsorted(course.cum, s, side="right") - 1,
                    0, len(course.seg_len) - 1))
    d = course.seg_dir[i]
    return math.atan2(-d[1], d[0])


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("directory", type=Path)
    parser.add_argument("--model", type=Path, default=P.PATHS["weights"])
    args = parser.parse_args()
    captures = args.directory / "captures.jsonl"
    if not captures.is_file():
        raise SystemExit(f"missing {captures}; run the controller with --capture-poses DIR")
    course = Course.from_json(PATH_JSON)
    detector = yolo_perception.YoloLineDetector(args.model, P.YOLO)
    detector.warm_up(np.zeros((P.CAMERA["height"], P.CAMERA["width"], 3), np.uint8))
    bev = perception_lib.Birdseye(P.CAMERA, P.BIRDSEYE)
    prior = bev.row_prior(P.SEGMENTATION["far_row_prior"])

    records = [json.loads(line) for line in captures.read_text(encoding="utf-8").splitlines() if line]
    detected, ious, errors, inferences = 0, [], [], []
    valid = 0
    # The classical fit is the reference: it is known to track the real frames
    # accurately (mean confidence ~0.99 in a normal run). Comparing with the
    # telemetry lateral is less reliable here because the captures include
    # heading error and sit near curve joints.
    classical = perception_lib.Birdseye(P.CAMERA, P.BIRDSEYE)
    for record in records:
        path = args.directory / record["image"]
        frame = cv2.imread(str(path))
        if frame is None:
            continue
        result = yolo_perception.perceive_yolo(frame, detector, bev, prior, P.FIT)
        mask = result["detection"]["mask"]
        conf = result["detection"]["det_conf"]
        detected += int(conf > P.GATE["det_conf"])
        inferences.append(result["detection"]["infer_ms"])

        expected, expected_mask = synth.render_scene(
            course, float(record["s"]), float(record["lateral"]),
            float(record["yaw"]) - track_yaw(course, float(record["s"])),
            jitter=0.0, rng=np.random.default_rng(0))
        truth = cv2.resize((expected_mask == synth.LINE).astype(np.uint8),
                           (frame.shape[1], frame.shape[0]),
                           interpolation=cv2.INTER_NEAREST).astype(bool)
        predicted = mask > P.GATE["mask_threshold"]
        union = truth | predicted
        ious.append(float((truth & predicted).sum() / max(int(union.sum()), 1)))
        reference = perception_lib.perceive(
            frame, classical, prior, P.SEGMENTATION, P.FIT)
        if (result["fit"]["confidence"] >= P.GATE["det_conf"]
                and reference["fit"]["confidence"] >= P.GATE["det_conf"]):
            valid += 1
            errors.append(abs(result["fit"]["c"] - reference["fit"]["c"]))

        overlay = frame.copy()
        overlay[predicted] = (0.35 * overlay[predicted] + 0.65 * np.array([0, 255, 0])).astype(np.uint8)
        overlay[truth & ~predicted] = (0, 0, 255)
        cv2.imwrite(str(path.with_suffix(".overlay.png")), overlay)

    rate = detected / max(len(records), 1)
    mean_iou = float(np.mean(ious)) if ious else 0.0
    mean_error_m = float(np.mean(errors)) if errors else float("inf")
    median_error_m = float(np.median(errors)) if errors else float("inf")
    print(f"frames           : {len(records)}")
    print(f"detection rate   : {rate * 100:.1f} %")
    print(f"mean line IoU    : {mean_iou:.3f}")
    print(f"compared frames   : {valid}")
    print(f"lateral diff vs classical: mean {mean_error_m * 1000:.1f} mm · "
          f"median {median_error_m * 1000:.1f} mm")
    print(f"inference ms     : mean {np.mean(inferences):.1f} · p95 {np.percentile(inferences, 95):.1f}"
          if inferences else "inference ms     : none")
    ok = (rate >= P.GATE["min_detection_rate"]
          and median_error_m < P.GATE["max_median_error_m"]
          and valid >= P.GATE["min_valid_fraction"] * len(records))
    print("GATE: " + ("PASS" if ok else "FAIL - do not drive with YOLO until this passes"))
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
