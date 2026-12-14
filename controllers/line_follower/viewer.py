"""Optional live camera window for the line follower.

The layout mirrors ``controllers/camera_probe/camera_probe.py``: raw camera on
the left with tracking text, detected line on the right as thick white pixels
on black.  Two detector backends produce masks in different coordinate frames:

* YOLO   - ``detection["mask"]`` is already a full image-sized HxW mask;
* classical - ``result["posterior"]`` is a small bird's-eye grid, so it is
  flipped vertically and resized to image size before display.

This module is imported only when the viewer is enabled; the default headless
path never touches OpenCV's GUI backend.
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

import cv2
import numpy as np


class LiveViewer:
    """Two-panel OpenCV window showing the camera and detected line."""

    def __init__(self, frame_size: tuple[int, int], config: dict):
        self.width, self.height = int(frame_size[0]), int(frame_size[1])
        self.cfg = config
        # cv2.waitKey reports one byte; ignore malformed multi-character keys.
        self.key_quit = str(config.get("key_quit", "q"))[:1].lower() or "q"
        self.key_snapshot = str(config.get("key_snapshot", "s"))[:1].lower() or "s"
        self._fps = 0.0
        self._enabled = True
        self._warned = False

    def show(self, frame_bgr: np.ndarray, result: dict, camera_meta: dict,
             timing: dict, program: dict | None = None,
             raw_frame: np.ndarray | None = None,
             enhance_stats: dict | None = None) -> bool:
        """Draw one frame; return True when the user asked to stop the run.

        ``frame_bgr`` is the enhanced frame (what perception saw);
        ``raw_frame`` is the unmodified camera frame shown beside it when
        ``show_enhanced`` is set.
        """
        if not self._enabled:
            return False
        try:
            canvas = self._compose(frame_bgr, result, camera_meta, timing, program,
                                   raw_frame, enhance_stats)
            cv2.imshow(self.cfg["window_name"], canvas)
            key = cv2.waitKey(1) & 0xFF
            if key == 27 or key == ord(self.key_quit):
                return True
            if key == ord(self.key_snapshot):
                self._snapshot(canvas)
            return False
        except Exception as exc:                      # GUI must never kill the drive
            if not self._warned:
                print(f"[viewer] disabled after GUI error: {exc!r}", file=sys.stderr)
                self._warned = True
            self._enabled = False
            return False

    def close(self) -> None:
        """Destroy the window; safe to call even after a mid-run GUI failure."""
        try:
            cv2.destroyAllWindows()
        except Exception:
            pass
        self._enabled = False

    # -- internals ---------------------------------------------------------
    def _compose(self, frame_bgr, result, camera_meta, timing, program=None,
                 raw_frame=None, enhance_stats=None):
        cfg = self.cfg
        left = np.asarray(frame_bgr, dtype=np.uint8).copy()
        h, w = left.shape[:2]
        if (w, h) != (self.width, self.height):
            left = cv2.resize(left, (self.width, self.height))
            h, w = self.height, self.width

        roi_y = int(h * 0.55)
        guide_x = w // 2
        if cfg.get("show_grid", True):
            grid_colour = tuple(c // 3 for c in self._color("color_text"))
            for gx in range(w // 4, w, w // 4):
                cv2.line(left, (gx, 0), (gx, h), grid_colour, 1)
            for gy in range(h // 4, h, h // 4):
                cv2.line(left, (0, gy), (w, gy), grid_colour, 1)
        cv2.line(left, (0, roi_y), (w, roi_y), self._color("color_roi"), 1)
        cv2.line(left, (guide_x, roi_y), (guide_x, h), self._color("color_guide"), 2)
        if cfg["show_crosshair"]:
            cv2.drawMarker(left, (guide_x, roi_y), self._color("color_accent"),
                           cv2.MARKER_CROSS, 12, 1)
            cv2.drawMarker(left, (guide_x, h // 2), self._color("color_accent"),
                           cv2.MARKER_CROSS, 12, 1)

        white = self._line_mask(result, (w, h))
        kernel_size = max(1, int(cfg["mask_thickness"]))
        if kernel_size > 1:
            white = cv2.dilate(white, np.ones((kernel_size, kernel_size), np.uint8))
        ys, xs = np.nonzero(white)
        if len(xs):
            cv2.circle(left, (int(xs.mean()), int(ys.mean())), 7,
                       self._color("color_primary"), -1)

        fit = result["fit"]
        detection = result.get("detection", {})
        vision_ms = float(timing.get("vision_ms", 0.0))
        frame_ms = float(timing.get("frame_ms", 0.0))
        alpha = 2.0 / (max(2, int(cfg["fps_window"])) + 1.0)
        instant = 1000.0 / frame_ms if frame_ms > 0 else 0.0
        self._fps = instant if self._fps == 0.0 else (1 - alpha) * self._fps + alpha * instant

        x = int(cfg["text_x"])
        gap = int(cfg["line_spacing"])
        y1 = int(cfg["block1_y"])
        self._text(left, [f"Error: {fit['c'] * 1000:+.1f} mm",
                          f"theta: {fit['a']:+.3f} 1/m"], x, y1,
                   self._color("color_primary"))
        self._text(left, [f"Latency: {vision_ms:.2f} ms",
                          f"Proc FPS: {self._fps:.1f}"], x, y1 + 2 * gap,
                   self._color("color_accent"))
        self._text(left, [
            f"a {fit['a']:+.4f}   b {fit['b']:+.4f}   c {fit['c']:+.4f}",
            f"conf {fit['confidence']:.3f}   cov {fit['coverage']:.3f}",
            f"residual {fit['residual_m'] * 1000:.2f} mm   n {fit['n_points']}",
            f"det_conf {detection.get('det_conf', float('nan')):.3f}",
            f"mask_px {detection.get('mask_px', 0)}   infer {detection.get('infer_ms', 0.0):.1f} ms",
        ], x, int(cfg["block2_y"]), self._color("color_primary"))
        mount = camera_meta.get("mount", (0.0, 0.0, 0.0))
        self._text(left, [
            f"mount x/y/z {mount[0]:+.3f} {mount[1]:+.3f} {mount[2]:+.3f} m",
            f"pitch {camera_meta.get('pitch_deg', 0.0):+.2f} deg"
            f"   roll {camera_meta.get('roll_deg', 0.0):+.2f} deg",
            f"cam yaw {camera_meta.get('yaw_deg', 0.0):+.2f} deg"
            f"   reading {camera_meta.get('reading', '?')}",
            f"mount error {camera_meta.get('mount_error_m', 0.0) * 1000:.2f} mm",
            f"source: calibration.measure",
        ], x, int(cfg["block3_y"]), self._color("color_primary"))

        if program:
            y4 = int(cfg["block4_y"])
            box = left.copy()
            cv2.rectangle(box, (0, max(0, y4 - 20)), (360, h), (0, 0, 0), -1)
            left = cv2.addWeighted(box, 0.68, left, 0.32, 0.0)
            status = str(program.get("status", "driving"))
            lines = [
                f"program: {program.get('project', '?')} · {program.get('controller', '?')}",
                f"world: {program.get('world', '?')} · detector {program.get('detector', '?')}",
                f"source: {program.get('source', '?')} · step {program.get('step', 0)}",
                f"start guard: {program.get('guard', {}).get('action', '?')}",
                f"status: {status} · progress {program.get('progress_m', 0.0):.2f} m",
            ]
            colour = (self._color("color_guide")
                      if "RESET" in status or "LOW" in status
                      else self._color("color_primary"))
            self._text(left, lines, x, y4, colour)

        if enhance_stats is not None:
            self._text(left, [
                f"enh {enhance_stats.get('enhance_ms', 0.0):.1f} ms   "
                f"clahe d {enhance_stats.get('clahe_delta', 0.0):.1f}   "
                f"sharp {enhance_stats.get('sharpness', 0.0):.2f}",
            ], x, int(cfg["block3_y"]) - gap, self._color("color_accent"))

        right = cv2.cvtColor(white, cv2.COLOR_GRAY2BGR)
        panels = [left, right]
        if cfg.get("show_enhanced", True) and raw_frame is not None:
            raw = np.asarray(raw_frame, dtype=np.uint8).copy()
            if raw.shape[:2] != (h, w):
                raw = cv2.resize(raw, (w, h))
            self._text(raw, ["RAW"], x, y1, self._color("color_accent"))
            self._text(left, ["ENHANCED"], x, y1, self._color("color_accent"))
            panels = [raw, left, right]
        canvas = np.hstack(panels)
        scale = float(cfg["panel_scale"])
        if abs(scale - 1.0) > 1e-6:
            canvas = cv2.resize(canvas, None, fx=scale, fy=scale)
        return canvas

    def _line_mask(self, result, size):
        cfg = self.cfg
        proposal = result.get("detection", {}).get("mask")
        if proposal is not None:
            arr = np.asarray(proposal, dtype=np.float32)
            if arr.shape != (size[1], size[0]):
                arr = cv2.resize(arr, size, interpolation=cv2.INTER_NEAREST)
        else:
            arr = np.flipud(np.asarray(result["posterior"], dtype=np.float32))
            arr = cv2.resize(arr, size, interpolation=cv2.INTER_NEAREST)
        return (arr > float(cfg["mask_threshold"])).astype(np.uint8) * 255

    def _text(self, image, lines, x, y, colour):
        font = cv2.FONT_HERSHEY_SIMPLEX
        scale = float(self.cfg["font_scale"])
        thickness = int(self.cfg["font_thickness"])
        gap = int(self.cfg["line_spacing"])
        for index, line in enumerate(lines):
            cv2.putText(image, line, (x, y + index * gap), font, scale,
                        colour, thickness, cv2.LINE_AA)

    def _color(self, key):
        return tuple(int(round(float(v))) for v in self.cfg[key])

    def _snapshot(self, canvas):
        directory = Path(self.cfg["snapshot_dir"])
        directory.mkdir(parents=True, exist_ok=True)
        name = time.strftime("viewer_%Y%m%dT%H%M%S.png")
        cv2.imwrite(str(directory / name), canvas)
