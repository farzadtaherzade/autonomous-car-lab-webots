"""YOLO line detection feeding the existing bird's-eye fit and control law.

The detector only produces a line mask. Everything after the mask is the same
chain the classical backend uses (bird's-eye warp -> weighted centre points ->
robust quadratic -> pure pursuit), so the control law, the debug overlay and
the run logger need no changes at all.
"""

from __future__ import annotations

import hashlib
import time
from pathlib import Path

import numpy as np

import perception as perception_lib
import params as P

# شناسه کلاس خط در دیتاست YOLO (از .env قابل تغییر است).
LINE_CLASS = P.DATASET["class_line"]


def _weights_hash(path: Path) -> str:
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()[:16]


class YoloLineDetector:
    """Load the weights once, then return a line mask per frame."""

    def __init__(self, weights: Path, settings: dict):
        from ultralytics import YOLO          # only needed when --detector yolo

        self.weights = Path(weights)
        if not self.weights.is_file():
            raise SystemExit(f"YOLO weights not found: {self.weights}")
        self.settings = settings
        self.imgsz = int(settings.get("imgsz", P.YOLO["imgsz"]))
        self.conf = float(settings.get("conf", P.YOLO["conf"]))
        wanted = str(settings.get("device", P.YOLO["device"]))
        try:
            import torch
            self.device = ("cuda" if wanted in ("cuda", "auto") and torch.cuda.is_available()
                           else "cpu")
        except ImportError:
            self.device = "cpu"
        self.model = YOLO(str(self.weights))
        self.model.to(self.device)
        self.model.eval()
        self.hash = _weights_hash(self.weights)
        self.info = {
            "device": self.device,
            "weights": str(self.weights),
            "model_hash": self.hash,
            "model_mb": round(self.weights.stat().st_size / 1e6, 2),
        }

    def warm_up(self, frame: np.ndarray) -> dict:
        """One throwaway forward pass, outside the control loop's timing."""
        # گرمکردن باعث بارگذاری CUDA و کERNELها میشود؛ در زمان دو حساب نشود.
        started = time.perf_counter()
        try:
            self.detect(frame)
        except Exception as exc:
            if self.device == "cuda":
                print(f"[yolo] CUDA inference failed ({exc!r}), falling back to CPU",
                      file=__import__("sys").stderr)
                self.device = "cpu"
                self.model.to("cpu")
                self.detect(frame)
            else:
                raise
        self.info["device"] = self.device
        self.info["warm_up_ms"] = round((time.perf_counter() - started) * 1000, 2)
        return self.info

    def detect(self, frame_bgr: np.ndarray) -> dict:
        """Return the line mask, its confidence and the inference time."""
        started = time.perf_counter()
        if frame_bgr.dtype != np.uint8:
            # تبدیل.float به uint8 ضروری است؛ در غیر اینصورت YOLO ماسک کل تصویر را
            # بهعنوان خط تشخیص میداد (اشکالی که در آزمون آفلاین پیدا شد).
            # The offline harness renders float images in [0, 1]; YOLO expects
            # 8-bit pixels and interprets floats as already-scaled RGB, which
            # silently changes every detection.
            scaled = frame_bgr if np.asarray(frame_bgr).max() > 1.5 else frame_bgr * 255.0
            frame_bgr = np.clip(scaled, 0, 255).astype(np.uint8)
        results = self.model(frame_bgr, imgsz=self.imgsz, conf=self.conf,
                             device=self.device, retina_masks=False,
                             verbose=False)
        infer_ms = (time.perf_counter() - started) * 1000.0
        height, width = frame_bgr.shape[:2]
        mask = np.zeros((height, width), dtype=np.float32)
        confidence = 0.0
        for result in results:
            names = result.names or {}
            boxes = result.boxes
            masks = result.masks
            if boxes is None or masks is None:
                continue
            for index, box in enumerate(boxes):
                class_id = int(box.cls[0]) if box.cls is not None else -1
                if class_id != LINE_CLASS:
                    continue
                if index >= len(masks.data):
                    continue
                component = masks.data[index].detach().cpu().numpy().astype(np.float32)
                if component.shape != (height, width):
                    import cv2
                    component = cv2.resize(component, (width, height),
                                           interpolation=cv2.INTER_LINEAR)
                mask = np.maximum(mask, component)
                confidence = max(confidence, float(box.conf[0]))
        return {
            "mask": mask,
            "det_conf": float(confidence),
            "mask_px": int((mask > P.GATE["mask_threshold"]).sum()),
            "infer_ms": round(infer_ms, 3),
            "classes": names,
        }


def perceive_yolo(frame_bgr: np.ndarray, detector: YoloLineDetector,
                  bev: perception_lib.Birdseye, prior: np.ndarray,
                  fit_settings: dict) -> dict:
    """Same output shape as ``perception.perceive``, plus detection details."""
    detection = detector.detect(frame_bgr)
    # ماسک تشخیصدادهشده از همان شبکه bird's-eye عبور میکند و سپس همان
    # برازش منحنی و کنترل pure pursuit اجرا میشود.
    bev_rgb = bev.warp(frame_bgr)
    posterior = bev.warp(detection["mask"][..., None])[..., 0] * bev.valid
    d, x, w, mass = perception_lib.centre_points(
        posterior, bev.d, bev.lat, prior,
        fit_settings["row_stride"], fit_settings["mass_half"])
    fit = perception_lib.fit_path(d, x, w, fit_settings)
    quality = np.exp(-((fit["residual_m"] / fit_settings["residual_tolerance_m"]) ** 2))
    fit["confidence"] = float(np.clip(
        fit["coverage"] * quality * detection["det_conf"], 0.0, 1.0))

    lum = perception_lib.to_luminance(bev_rgb)
    dark = posterior > 0.5
    segmentation = {
        "mu_dark": float(np.mean(lum[dark])) if dark.any() else 0.0,
        "mu_light": float(np.mean(lum[bev.valid & ~dark])) if (bev.valid & ~dark).any() else 0.0,
        "contrast": 1.0 if dark.any() else 0.0,
        "line_fraction": float(dark.sum() / max(int(bev.valid.sum()), 1)),
    }
    return {
        "bev_rgb": bev_rgb,
        "posterior": posterior.astype(np.float32),
        "segmentation": segmentation,
        "points": {"d": d, "x": x, "w": w, "mass": mass},
        "fit": fit,
        "detection": detection,
    }
