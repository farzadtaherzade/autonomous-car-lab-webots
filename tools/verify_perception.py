#!/usr/bin/env python3
"""Check the perception pipeline against scenes whose answer we already know.

Two tests, both runnable without Webots:

1. ``synthetic`` - draw a camera image by ray-casting a ground plane that
   contains a road band and a centreline with a *known* quadratic shape, run
   the real pipeline on it, and compare the recovered curve with the truth.
2. ``frame`` - run the pipeline on a PPM frame captured from the simulator
   (``tools/capture_frame.py``) and report what it saw; ``--png`` writes a
   side-by-side preview.

    python tools/verify_perception.py                 # synthetic suite
    python tools/verify_perception.py --ppm logs/probe/frame.ppm --png
"""

from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "controllers" / "line_follower"))

import params as P                     # noqa: E402
import perception as perception_lib    # noqa: E402

# آزمون آفلاین همان مقادیری را استفاده میکند که در دنیای واقعی وجود دارد.
ROAD_HALF = P.VERIFY["road_half"]
LINE_HALF = P.VERIFY["line_half"]


def render_scene(bev: perception_lib.Birdseye, a: float, b: float, c: float,
                 with_line: bool = True, noise: float = 0.02, *,
                 backdrop: float = 0.16, floor: float = 0.94,
                 road: float = 0.78, line: float = 0.05,
                 seed: int = 7) -> np.ndarray:
    """Ray-cast the ground plane into a camera image.

    Each pixel is turned into a ray, the ray is intersected with the floor, and
    the world is painted from that ground point: light floor, grey road band,
    dark centreline whose lateral offset is ``a*d^2 + b*d + c``.
    """
    h, w = bev.image_h, bev.image_w
    u, v = np.meshgrid(np.arange(w), np.arange(h))
    xn = (u + 0.5 - bev.cx) / bev.focal
    yn = -(v + 0.5 - bev.cy) / bev.focal
    rays_cam = np.stack([xn, yn, -np.ones_like(xn)], axis=-1)
    rays = rays_cam @ bev.rot.T                       # camera frame -> robot frame
    floor_y = -bev.height
    denom = rays[..., 1]
    ok = np.abs(denom) > 1e-6
    t = np.where(ok, (floor_y - bev.mount[1]) / np.where(ok, denom, 1.0), -1.0)
    points = bev.mount + rays * t[..., None]
    forward = points[..., 0]
    lateral = points[..., 2]
    on_ground = ok & (t > 0) & (forward > -1.0)

    line_x = a * forward ** 2 + b * forward + c
    # Keyword-only colours let the demo compare dark/bright scenes; defaults
    # are exactly the original grey values, so the test suite is unchanged.
    image = np.full((h, w, 3), backdrop, dtype=np.float32)   # out of arena
    image[on_ground] = floor                                 # arena floor
    road_zone = on_ground & (np.abs(lateral - line_x) < ROAD_HALF) & (forward > 0.0)
    image[road_zone] = road
    if with_line:
        line_zone = road_zone & (np.abs(lateral - line_x) < LINE_HALF)
        image[line_zone] = line
    # a gentle light falloff + sensor noise keeps the model honest
    gradient = 1.0 - 0.12 * np.clip(forward / 0.6, 0.0, 1.0)
    image *= gradient[..., None]
    image += np.random.default_rng(seed).normal(0.0, noise, image.shape).astype(np.float32)
    return np.clip(image, 0.0, 1.0)


def run_pipeline(frame: np.ndarray, detector=None):
    bev = perception_lib.Birdseye(P.CAMERA, P.BIRDSEYE)
    prior = bev.row_prior(P.SEGMENTATION["far_row_prior"])
    if detector is None:
        return bev, perception_lib.perceive(frame, bev, prior, P.SEGMENTATION, P.FIT)
    import yolo_perception
    return bev, yolo_perception.perceive_yolo(frame, detector, bev, prior, P.FIT)


def steering_sign(fit: dict) -> float:
    import control as control_lib
    cmd = control_lib.command(fit, fit["confidence"], 0.0, P.VERIFY["dt"],
                              P.CONTROL, P.VEHICLE)
    return cmd["omega"]


def synthetic_suite(detector=None) -> int:
    import time
    import control as control_lib

    cases = [
        # name, a, b, c, expected omega sign (0 = straight)
        ("straight, centred", 0.0, 0.0, 0.0, 0.0),
        ("straight, 60 mm right", 0.0, 0.0, 0.06, -1.0),
        ("curving right", 0.5, 0.0, 0.0, -1.0),
        ("curving left", -0.4, 0.0, -0.03, 1.0),
    ]
    near, far = P.VERIFY["near"], P.VERIFY["far"]
    print(f"{'case':22} {'a_t':>5} {'a_fit':>5} {'e@300':>7} {'e@550':>7} "
          f"{'resid':>7} {'conf':>5} {'omega':>7} {'ms':>6}  verdict")
    failures = []
    for name, a, b, c, sign in cases:
        frame = render_scene(perception_lib.Birdseye(P.CAMERA, P.BIRDSEYE), a, b, c)
        started = time.perf_counter()
        _bev, result = run_pipeline(frame, detector)
        elapsed = (time.perf_counter() - started) * 1000.0
        fit = result["fit"]
        omega = steering_sign(fit)
        err_near = control_lib.lateral_at(fit, near) - (a * near ** 2 + b * near + c)
        err_far = control_lib.lateral_at(fit, far) - (a * far ** 2 + b * far + c)
        ok = (
            abs(fit["a"] - a) < P.VERIFY["max_a_error"]
            and abs(err_near) < P.VERIFY["max_near_error"]
            and abs(err_far) < P.VERIFY["max_far_error"]
            and fit["residual_m"] < P.VERIFY["max_residual"]
            and fit["confidence"] > P.VERIFY["min_confidence"]
            and (sign == 0.0 or math.copysign(1.0, omega) == sign)
        )
        if not ok:
            failures.append(name)
        print(f"{name:22} {a:5.2f} {fit['a']:5.2f} {err_near * 1000:+6.1f}mm "
              f"{err_far * 1000:+6.1f}mm {fit['residual_m'] * 1000:6.1f}mm "
              f"{fit['confidence']:5.2f} {omega:7.2f} {elapsed:6.1f}  "
              f"{'ok' if ok else 'FAIL'}")

    # No line at all: the model must report low confidence and the speed gate
    # must pull the car down without any branch in the control law.
    frame = render_scene(perception_lib.Birdseye(P.CAMERA, P.BIRDSEYE), 0.0, 0.0, 0.0,
                         with_line=False)
    _bev, result = run_pipeline(frame, detector)
    fit = result["fit"]
    cmd = control_lib.command(fit, fit["confidence"], 0.0, P.VERIFY["dt"],
                              P.CONTROL, P.VEHICLE)
    quiet_ok = (fit["confidence"] < 0.5
                and cmd["speed_mps"] < P.CONTROL["speed_max_mps"] - 0.05)
    if not quiet_ok:
        failures.append("no-line frame")
    print(f"{'no line on the road':22} {'-':>5} {fit['a']:5.2f} {'-':>7} {'-':>7} "
          f"{fit['residual_m'] * 1000:6.1f}mm {fit['confidence']:5.2f} "
          f"{cmd['omega']:7.2f} {'':>6}  "
          f"{'ok' if quiet_ok else 'FAIL'} (speed {cmd['speed_mps']:.2f} m/s)")

    print()
    if failures:
        print(f"FAILED: {len(failures)} case(s): {', '.join(failures)}")
        return 1
    print("all synthetic cases passed")
    return 0


def read_ppm(path: Path) -> np.ndarray:
    data = path.read_bytes()
    parts = data.split(maxsplit=4)
    if parts[0] != b"P6":
        raise SystemExit(f"{path} is not a binary PPM (P6)")
    width, height = int(parts[1]), int(parts[2])
    pixels = np.frombuffer(parts[4][:width * height * 3], dtype=np.uint8)
    return pixels.reshape(height, width, 3).astype(np.float32) / 255.0


def frame_report(path: Path, write_png: bool) -> int:
    frame = read_ppm(path)
    bev, result = run_pipeline(frame)
    fit = result["fit"]
    seg = result["segmentation"]
    print(f"frame            : {path}  {frame.shape[1]}x{frame.shape[0]}")
    print(f"model clusters   : dark {seg['mu_dark']:.3f} / light {seg['mu_light']:.3f} "
          f"(contrast {seg['contrast']:.3f})")
    print(f"line pixels      : {seg['line_fraction'] * 100:.2f} % of the bird's-eye view")
    print(f"fit              : a={fit['a']:+.3f}  b={fit['b']:+.3f}  "
          f"c={fit['c'] * 1000:+.1f} mm")
    print(f"residual         : {fit['residual_m'] * 1000:.1f} mm over {fit['n_points']} rows")
    print(f"confidence       : {fit['confidence']:.3f}")
    if write_png:
        try:
            import cv2
        except ImportError:
            print("OpenCV not available - skipping PNG preview", file=sys.stderr)
            return 0
        bev_img = np.clip(result["bev_rgb"] * 255, 0, 255).astype(np.uint8)
        heat = (np.clip(result["posterior"], 0, 1) * 255).astype(np.uint8)
        heat = cv2.applyColorMap(cv2.resize(heat, None, fx=3, fy=3,
                                            interpolation=cv2.INTER_NEAREST),
                                 cv2.COLORMAP_INFERNO)
        left = cv2.resize(bev_img, None, fx=3, fy=3, interpolation=cv2.INTER_NEAREST)
        canvas = np.hstack([left, heat])
        out = path.with_suffix(".perception.png")
        cv2.imwrite(str(out), canvas)
        print(f"preview          : {out}")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ppm", type=Path, default=None, help="PPM frame captured from Webots")
    parser.add_argument("--png", action="store_true", help="write a preview next to the PPM")
    parser.add_argument("--detector", choices=("classical", "yolo"), default="classical")
    parser.add_argument("--model", type=Path, default=P.PATHS["weights"])
    args = parser.parse_args()
    detector = None
    if args.detector == "yolo":
        import yolo_perception
        detector = yolo_perception.YoloLineDetector(args.model, P.YOLO)
        detector.warm_up(np.zeros((P.CAMERA["height"], P.CAMERA["width"], 3), np.uint8))
    if args.ppm:
        return frame_report(args.ppm, args.png)
    return synthetic_suite(detector)


if __name__ == "__main__":
    raise SystemExit(main())
