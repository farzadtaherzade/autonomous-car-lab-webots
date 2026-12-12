#!/usr/bin/env python3
"""Offline line-detection demo: black background vs white background.

Renders the same centreline twice, runs the real perception pipeline on both
frames, marks the detected line centroid with a green dot, and writes a
side-by-side PNG. OpenCV can also show the image in a live window.

    python tools/demo_line_detection.py                # window + PNG
    python tools/demo_line_detection.py --no-window   # PNG only
    python tools/demo_line_detection.py --detector yolo --no-window
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "controllers" / "line_follower"))

import verify_perception as V  # noqa: E402

P = V.P

# Same geometry in both feeds; only brightness changes.
BLACK = {"backdrop": 0.00, "floor": 0.14, "road": 0.55, "line": 0.02}
WHITE = {"backdrop": 0.98, "floor": 0.96, "road": 0.82, "line": 0.06}
SHAPE = (0.0, 0.0, 0.04)          # a, b, c of the true centreline
SEED = 7


def _colour(key: str) -> tuple[int, int, int]:
    return tuple(int(round(float(v))) for v in P.VIEW[key])


def centroid_and_mask(result: dict, size: tuple[int, int]):
    """Mirror viewer.py: mask -> threshold -> mean pixel of the line."""
    detection = result.get("detection", {})
    proposal = detection.get("mask")
    if proposal is not None:
        arr = np.asarray(proposal, dtype=np.float32)
        if arr.shape != (size[1], size[0]):
            arr = cv2.resize(arr, size, interpolation=cv2.INTER_NEAREST)
    else:
        arr = np.flipud(np.asarray(result["posterior"], dtype=np.float32))
        arr = cv2.resize(arr, size, interpolation=cv2.INTER_NEAREST)
    mask = (arr > float(P.VIEW["mask_threshold"])).astype(np.uint8) * 255
    ys, xs = np.nonzero(mask)
    if not len(xs):
        return None, mask
    return (int(xs.mean()), int(ys.mean())), mask


def make_detector(args):
    if args.detector == "classical":
        return None
    import yolo_perception as yolo_lib              # noqa: E402
    detector = yolo_lib.YoloLineDetector(Path(args.model), P.YOLO)
    detector.warm_up(np.zeros((P.CAMERA["height"], P.CAMERA["width"], 3),
                              dtype=np.uint8))
    return detector


def panel(frame: np.ndarray, result: dict, title: str) -> tuple[np.ndarray, bool]:
    h, w = frame.shape[:2]
    image = np.clip(frame * 255.0, 0.0, 255.0).astype(np.uint8)
    bgr = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    dot, _ = centroid_and_mask(result, (w, h))
    if dot is not None:
        cv2.circle(bgr, dot, 7, _colour("color_primary"), -1)

    # Dark translucent box keeps the numbers readable on either background.
    box = bgr.copy()
    cv2.rectangle(box, (0, 0), (300, 118), (0, 0, 0), -1)
    bgr = cv2.addWeighted(box, 0.72, bgr, 0.28, 0.0)
    fit = result["fit"]
    lines = [
        title,
        f"conf {fit['confidence']:.3f}   a {fit['a']:+.4f}",
        f"c {fit['c'] * 1000:+.1f} mm   resid {fit['residual_m'] * 1000:.2f} mm",
        f"dot {dot if dot is not None else 'none'}   n {fit['n_points']}",
    ]
    font = cv2.FONT_HERSHEY_SIMPLEX
    scale = float(P.VIEW["font_scale"])
    thickness = int(P.VIEW["font_thickness"]) + 1
    gap = int(P.VIEW["line_spacing"])
    x = int(P.VIEW["text_x"])
    for index, text in enumerate(lines):
        colour = _colour("color_primary") if index == 0 else _colour("color_accent")
        cv2.putText(bgr, text, (x, 22 + index * gap), font, scale,
                    colour, thickness, cv2.LINE_AA)
    return bgr, dot is not None and fit["confidence"] >= float(P.VERIFY["min_confidence"])


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--detector", choices=("classical", "yolo"),
                        default="classical")
    parser.add_argument("--model", default=str(P.PATHS["weights"]))
    parser.add_argument("--out", default=str(P.PATHS["probe_out"] / "line_detection_demo.png"))
    parser.add_argument("--no-window", action="store_true",
                        help="write the PNG without opening OpenCV")
    args = parser.parse_args()

    bev = V.perception_lib.Birdseye(P.CAMERA, P.BIRDSEYE)
    detector = make_detector(args)
    frames = [
        (name, V.render_scene(bev, *SHAPE, seed=SEED, **colours))
        for name, colours in (("BLACK background", BLACK), ("WHITE background", WHITE))
    ]
    panels = []
    rows = []
    for name, frame in frames:
        _, result = V.run_pipeline(frame, detector)
        image, ok = panel(frame, result, name)
        panels.append(image)
        fit = result["fit"]
        rows.append((name, fit["confidence"], fit["a"], fit["c"] * 1000,
                     fit["residual_m"] * 1000, ok))

    overall = all(row[-1] for row in rows)
    h, w = panels[0].shape[:2]
    banner = np.full((40, len(panels) * w, 3), 25, dtype=np.uint8)
    verdict = "PASS" if overall else "FAIL"
    colour = _colour("color_primary") if overall else (40, 40, 255)
    cv2.putText(banner, f"LINE DETECTION DEMO  -  {verdict}", (12, 28),
                cv2.FONT_HERSHEY_SIMPLEX, 0.9, colour, 2, cv2.LINE_AA)
    canvas = np.vstack([banner, np.hstack(panels)])

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    cv2.imwrite(str(out), canvas)

    print(f"{'feed':20s} {'conf':>7s} {'a':>9s} {'c(mm)':>9s} {'res(mm)':>9s} verdict")
    for name, conf, a, c_mm, res_mm, ok in rows:
        print(f"{name:20s} {conf:7.3f} {a:+9.4f} {c_mm:+9.2f} {res_mm:9.2f} "
              f"{'PASS' if ok else 'FAIL'}")
    print(f"overall: {'PASS' if overall else 'FAIL'} · detector {args.detector} · PNG {out}")

    if not args.no_window:
        try:
            cv2.imshow("Line Detection - Black vs White", canvas)
            print("window open: press any key to close")
            cv2.waitKey(0)
        except Exception as exc:
            print(f"[demo] GUI unavailable ({exc!r}); PNG was still written",
                  file=sys.stderr)
        finally:
            try:
                cv2.destroyAllWindows()
            except Exception:
                pass
    return 0 if overall else 1


if __name__ == "__main__":
    sys.exit(main())
