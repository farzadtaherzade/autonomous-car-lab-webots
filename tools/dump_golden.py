"""Freeze Python perception outputs as binary fixtures for the C++ parity test.

The fixtures use the same synthetic renderer as ``tools/verify_perception.py``,
but store uint8 frames so the C++ path receives the same staging it sees from
Webots.  Golden values are the full-precision Python outputs.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "controllers" / "line_follower"))
sys.path.insert(0, str(ROOT / "tools"))

import camera_enhance as enhance_lib  # noqa: E402
import params as P  # noqa: E402
import perception as perception_lib  # noqa: E402
from verify_perception import render_scene  # noqa: E402

OUT = ROOT / "cpp" / "tests" / "fixtures"
CASES = [
    (0.0, 0.0, 0.04),
    (0.6, 0.0, -0.05),
    (-0.5, 0.1, 0.02),
    (0.0, 0.3, -0.08),
    (0.4, -0.2, 0.06),
]


def save_array(path: Path, array: np.ndarray) -> None:
    path.write_bytes(np.ascontiguousarray(array).tobytes())


def main() -> int:
    OUT.mkdir(parents=True, exist_ok=True)
    bev = perception_lib.Birdseye(P.CAMERA, P.BIRDSEYE)
    prior = bev.row_prior(P.SEGMENTATION["far_row_prior"])
    manifest = {
        "image": {"width": bev.image_w, "height": bev.image_h},
        "grid": {"rows": bev.rows, "cols": bev.cols},
        "cases": [],
    }
    for index, (a, b, c) in enumerate(CASES):
        scene = render_scene(bev, a, b, c, seed=100 + index)
        raw = np.clip(scene * 255.0, 0, 255).astype(np.uint8)
        # The runtime enhances before perception. Fixtures store the RAW
        # frame; the C++ test enhances it with its own implementation
        # before perceiving (which is exactly what the parity check wants:
        # it proves both enhancement implementations agree). Python here
        # enhances with the Python implementation, then perceives.
        frame, _stats = enhance_lib.enhance(raw, P.ENHANCE)
        result = perception_lib.perceive(
            frame, bev, prior, P.SEGMENTATION, P.FIT)
        prefix = f"case{index}"
        save_array(OUT / f"{prefix}_frame.bin", raw)
        save_array(OUT / f"{prefix}_posterior.bin",
                   result["posterior"].astype(np.float32))
        for name in ("d", "x", "w", "mass"):
            save_array(OUT / f"{prefix}_{name}.bin",
                       np.asarray(result["points"][name], dtype=np.float64))
        fit = {key: float(value) for key, value in result["fit"].items()}
        seg = {key: float(value) for key, value in
               result["segmentation"].items() if isinstance(value, (int, float))}
        manifest["cases"].append({
            "name": prefix,
            "truth": {"a": a, "b": b, "c": c},
            "fit": fit,
            "segmentation": seg,
            "weights": [float(v) for v in result["segmentation"].get("weights", [])],
        })
    (OUT / "manifest.json").write_text(
        json.dumps(manifest, indent=2), encoding="utf-8")
    print(f"golden fixtures: {len(CASES)} cases -> {OUT}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
