"""Offline parity check: C++ YOLO (OpenCV DNN / ONNX Runtime) vs Python Ultralytics.

Renders one synthetic frame with tools.verify_perception, runs the Python
YOLO pipeline on it, runs the compiled C++ yolo_parity harness on the same
frame + ONNX export, and compares det_conf / mask_px / mask / posterior /
fit confidence.

Usage:
    .venv/Scripts/python.exe tools/check_yolo_parity.py
    ... --model cpp/models/line_yolov8n_seg.onnx --exe cpp/build/yolo_parity.exe

Exit code 0 = parity within tolerance, 1 = mismatch, 2 = environment missing.
"""

from __future__ import annotations

import argparse
import shutil
import subprocess
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "controllers" / "line_follower"))

import verify_perception as vp  # noqa: E402
import params as P  # noqa: E402


def ppm_bytes(frame_rgb: np.ndarray) -> bytes:
    h, w = frame_rgb.shape[:2]
    return f"P6\n{w} {h}\n255\n".encode() + frame_rgb.astype(np.uint8).tobytes()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", default=str(ROOT / "cpp" / "models" / "line_yolov8n_seg.onnx"))
    parser.add_argument("--weights", default=str(P.PATHS["weights"]))
    parser.add_argument("--exe", default=str(ROOT / "cpp" / "build" / "yolo_parity.exe"))
    parser.add_argument("--workdir", default=str(ROOT / "logs" / "probe" / "yolo_parity"))
    parser.add_argument("--curve", default="0,0,0",
                        help="a,b,c quadratic coefficients for the rendered line")
    args = parser.parse_args()

    workdir = Path(args.workdir)
    workdir.mkdir(parents=True, exist_ok=True)
    if not Path(args.exe).is_file():
        print(f"yolo_parity exe not found: {args.exe}\nbuild it via "
              "cmake -DLAB_BUILD_YOLO=ON .. && cmake --build .", file=sys.stderr)
        return 2
    if not Path(args.model).is_file():
        print(f"ONNX model not found: {args.model}", file=sys.stderr)
        return 2

    # --- synthetic frame (same renderer the golden fixtures use) ---
    import perception as perception_lib

    bev_py_default = perception_lib.Birdseye(P.CAMERA, P.BIRDSEYE)
    try:
        a, b, c = (float(v) for v in args.curve.split(","))
    except ValueError:
        print(f"--curve must be 'a,b,c', got {args.curve!r}", file=sys.stderr)
        return 2
    frame = vp.render_scene(bev_py_default, a, b, c)  # float RGB in [0,1]
    frame_u8 = np.clip(np.round(frame * 255.0), 0, 255).astype(np.uint8)
    # render_scene paints grey values (R=G=B), so RGB==BGR here; the phase-2
    # harness treated these bytes as BGR. Convert explicitly so coloured
    # frames could be added later without silently swapping channels.
    frame_bgr = frame_u8[:, :, ::-1].copy()
    ppm_path = workdir / "frame.ppm"
    # The harness reads PPM bytes as BGR (like the Webots camera), so write
    # the BGR frame. (Grey synthetic content makes this a no-op today.)
    ppm_path.write_bytes(ppm_bytes(frame_bgr))

    # --- Python side ---
    import yolo_perception as yolo_lib

    bev = bev_py_default
    prior = bev.row_prior(P.SEGMENTATION["far_row_prior"])
    detector = yolo_lib.YoloLineDetector(Path(args.weights), P.YOLO)
    detector.warm_up(np.zeros((P.CAMERA["height"], P.CAMERA["width"], 3), dtype=np.uint8))
    result = yolo_lib.perceive_yolo(frame_bgr, detector, bev, prior, P.FIT)
    det = result["detection"]
    fit = result["fit"]
    mask_py = det["mask"].astype(np.float32)
    post_py = result["posterior"].astype(np.float32)
    mask_py.tofile(workdir / "py_mask.bin")
    post_py.tofile(workdir / "py_posterior.bin")

    # --- C++ side ---
    prefix = str(workdir / "cpp")
    proc = subprocess.run([args.exe, args.model, str(ppm_path), prefix],
                          capture_output=True, text=True)
    print(proc.stdout)
    if proc.returncode != 0:
        print(proc.stderr, file=sys.stderr)
        return 2
    cpp = {}
    for line in proc.stdout.splitlines():
        parts = line.split()
        if len(parts) == 2 and parts[0] not in ("backend",):
            try:
                cpp[parts[0]] = float(parts[1])
            except ValueError:
                cpp[parts[0]] = parts[1]

    mask_cpp = np.fromfile(prefix + "_mask.bin", dtype=np.float32)
    post_cpp = np.fromfile(prefix + "_posterior.bin", dtype=np.float32)
    if mask_cpp.size != mask_py.size or post_cpp.size != post_py.size:
        print(f"size mismatch: mask cpp={mask_cpp.size} py={mask_py.size}; "
              f"posterior cpp={post_cpp.size} py={post_py.size}", file=sys.stderr)
        return 1
    mask_cpp = mask_cpp.reshape(mask_py.shape)
    post_cpp = post_cpp.reshape(post_py.shape)

    print("--- Python (Ultralytics) ---")
    print(f"det_conf {det['det_conf']:.4f}  mask_px {det['mask_px']}  "
          f"infer_ms {det['infer_ms']:.2f}")
    print(f"conf {fit['confidence']:.6f}  coverage {fit['coverage']:.6f}  "
          f"residual_m {fit['residual_m']:.6f}  n_points {fit['n_points']}")
    print("--- C++ (yolo_parity) ---")
    print(f"det_conf {cpp.get('det_conf')}  mask_px {cpp.get('mask_px')}  "
          f"infer_ms {cpp.get('infer_ms')}")
    print(f"conf {cpp.get('conf')}  coverage {cpp.get('coverage')}  "
          f"residual_m {cpp.get('residual_m')}  n_points {cpp.get('n_points')}")

    mask_absdiff = np.abs(mask_cpp.astype(np.float64) - mask_py.astype(np.float64))
    post_absdiff = np.abs(post_cpp.astype(np.float64) - post_py.astype(np.float64))
    flips = int(((mask_py > 0.5) != (mask_cpp > 0.5)).sum())
    d_conf = abs(float(cpp.get("conf", -1)) - fit["confidence"])
    d_det = abs(float(cpp.get("det_conf", -1)) - det["det_conf"])
    d_px = abs(int(cpp.get("mask_px", -1)) - det["mask_px"])
    print(f"mask      mean|diff| {mask_absdiff.mean():.2e}  max {mask_absdiff.max():.3f}  "
          f"pixels>0.05 {int((mask_absdiff > 0.05).sum())}  threshold flips {flips}")
    print(f"posterior mean|diff| {post_absdiff.mean():.2e}  max {post_absdiff.max():.3f}")

    # Parity contract: scalar outputs within tolerance; masks agree except
    # for float-rounding edge pixels (ORT conv kernels vs torch differ in
    # the last bits, flipping a handful of boundary pixels). A max-pixel
    # gate would fail on those; mean/flip gates capture the real contract.
    tol_conf, tol_det, tol_px = 0.02, 0.02, 400
    ok = (d_conf <= tol_conf and d_det <= tol_det and d_px <= tol_px
          and mask_absdiff.mean() < 1e-3 and post_absdiff.mean() < 1e-3
          and flips <= max(50, det["mask_px"] // 100))
    print(f"det_conf diff {d_det:.4f} (tol {tol_det}); mask_px diff {d_px} (tol {tol_px}); "
          f"fit conf diff {d_conf:.4f} (tol {tol_conf})")
    print("PARITY PASS" if ok else "PARITY FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
