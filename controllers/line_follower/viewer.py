"""Live front-camera overlays, detection mask, and run metrics."""

from __future__ import annotations

import sys
import time
from pathlib import Path

import cv2
import numpy as np


class LiveViewer:
    """Live OpenCV report for a Python controller run."""

    def __init__(self, bev, config: dict):
        self.bev = bev
        self.width, self.height = bev.image_w, bev.image_h
        self.cfg = config
        # cv2.waitKey reports one byte; ignore malformed multi-character keys.
        self.key_quit = str(config.get("key_quit", "q"))[:1].lower() or "q"
        self.key_snapshot = str(config.get("key_snapshot", "s"))[:1].lower() or "s"
        self._fps = 0.0
        self._window_open = False
        self._overlays = [bool(config.get("show_grid", True)), True, True]
        self._enabled = True
        self._warned = False

    def show(self, frame_bgr, result, camera_meta, timing, program=None, command=None,
             raw_frame=None, enhance_stats=None) -> bool:
        """Show the current frame and return True when the operator stops the run."""
        if not self._enabled:
            return False
        try:
            canvas = self._compose(frame_bgr, result, camera_meta, timing, program,
                                   command, raw_frame, enhance_stats)
            name = self.cfg["window_name"]
            if not self._window_open:
                cv2.namedWindow(name, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
                height, width = canvas.shape[:2]
                scale = min(1.0, 1440 / width, 780 / height)
                cv2.resizeWindow(name, round(width * scale), round(height * scale))
                self._window_open = True
            cv2.imshow(name, canvas)
            key = cv2.waitKey(1) & 0xFF
            if key == 27 or key == ord(self.key_quit):
                return True
            if key == ord(self.key_snapshot):
                self._snapshot(canvas)
            if ord("1") <= key <= ord("3"):
                index = key - ord("1")
                self._overlays[index] = not self._overlays[index]
            return False
        except Exception as exc:
            if not self._warned:
                print(f"[viewer] disabled after GUI error: {exc!r}", file=sys.stderr)
                self._warned = True
            self._enabled = False
            return False

    def close(self) -> None:
        """Destroy the window; safe to call even after a mid-run GUI failure."""
        try:
            if self._window_open:
                cv2.destroyWindow(self.cfg["window_name"])
        except Exception:
            pass
        self._enabled = False

    def _compose(self, frame_bgr, result, camera_meta, timing, program,
                 command, raw_frame, enhance_stats):
        cfg = self.cfg
        h, w = self.height, self.width
        camera = (raw_frame if raw_frame is not None else frame_bgr).copy()
        fit = result["fit"]
        detected = (result["posterior"] > cfg["mask_threshold"]) & self.bev.valid
        rows, cols = np.nonzero(detected)

        grid_on, path_on, dot_on = self._overlays
        if grid_on:
            for x in (w // 4, w // 2, 3 * w // 4):
                cv2.line(camera, (x, 0), (x, h - 1), (102, 110, 117), 1)
            for y in (h // 4, h // 2, 3 * h // 4):
                cv2.line(camera, (0, y), (w - 1, y), (102, 110, 117), 1)
            if cfg.get("show_crosshair", True):
                cv2.drawMarker(camera, (w // 2, h // 2), self._color("color_accent"),
                               cv2.MARKER_CROSS, 18, 1, cv2.LINE_AA)

        if path_on and rows.size:
            self._draw_path(camera, fit)
        if dot_on and rows.size:
            # Choose an actual positive cell near the steering target. Map that
            # cell back through the same calibrated grid used to sample the camera.
            if command is None:
                # Camera probes do not compute a steering target.
                distance = (self.bev.d[rows] - np.median(self.bev.d[rows])) ** 2
                distance += (self.bev.lat[cols] - np.median(self.bev.lat[cols])) ** 2
            else:
                distance = (self.bev.d[rows] - command["lookahead_m"]) ** 2
                distance += (self.bev.lat[cols] - command["target_offset_m"]) ** 2
            index = int(np.argmin(distance))
            row, col = rows[index], cols[index]
            pt = (round(float(self.bev.u[row, col])), round(float(self.bev.v[row, col])))
            cv2.circle(camera, pt, 10, (0, 0, 0), 3, cv2.LINE_AA)
            cv2.circle(camera, pt, 7, self._color("color_primary"), -1, cv2.LINE_AA)

        mask = np.flipud(detected.astype(np.uint8) * 255)
        mask = cv2.resize(mask, (w, h), interpolation=cv2.INTER_NEAREST)
        kernel_size = max(1, int(cfg["mask_thickness"]))
        if kernel_size > 1:
            mask = cv2.dilate(mask, np.ones((kernel_size, kernel_size), np.uint8))
        panels = [("FRONT CAMERA", camera)]
        if raw_frame is not None and cfg.get("show_enhanced", True):
            panels.append(("DETECTOR INPUT", frame_bgr))
        panels.append(("DETECTED LINE / BIRD'S-EYE", cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)))

        x = int(cfg["text_x"])
        gap = max(16, int(cfg["line_spacing"]))
        ink = self._color("color_text")
        accent = self._color("color_accent")
        muted = (174, 183, 192)
        bar_h = 40
        panel_gap = 4
        panel_w = len(panels) * w + (len(panels) - 1) * panel_gap
        canvas = np.full((bar_h + h + 8 * gap + 38, panel_w, 3), (25, 30, 37), np.uint8)
        for i, (title, panel) in enumerate(panels):
            offset = i * (w + panel_gap)
            self._text(canvas, [title], offset + x, 26, ink)
            canvas[bar_h:bar_h + h, offset:offset + w] = panel

        frame_ms = timing["frame_ms"]
        instant = 1000 / frame_ms if frame_ms > 0 else 0.0
        alpha = 2.0 / (max(2, int(cfg["fps_window"])) + 1.0)
        self._fps = self._fps + alpha * (instant - self._fps) if self._fps else instant
        detection = result.get("detection")
        run_lines = ["Python / Camera probe", "Classical brightness model"]
        steering = "Camera probe / no wheel commands"
        if program is not None and command is not None:
            measured = program["measured_speed_mps"]
            measured_text = f"{measured:.2f} m/s" if measured is not None else "pending"
            run_lines = [
                f"Python / {program['algorithm']} / {program['detector_runtime']}",
                f"{program['status'].upper()}    Step {program['step']}    Sim {program['sim_time_s']:.2f} s",
                f"Course {program['progress_m']:.2f} m    Passes {program['passes']}",
                f"Measured {measured_text}    Target {command['speed_mps']:.2f} m/s",
                f"Wheels L {command['left_motor_rad_s']:+.1f}    R {command['right_motor_rad_s']:+.1f} rad/s",
            ]
            steering = (f"Look-ahead {command['lookahead_m']:.2f} m"
                        f"    Yaw rate {command['omega']:+.2f} rad/s")
        enhance_ms = (enhance_stats or {}).get("enhance_ms", 0.0)
        groups = [
            ("RUN", run_lines),
            ("DETECTION & STEERING", [
                f"Fit confidence {fit['confidence']:.3f}    Coverage {fit['coverage']:.3f}",
                f"Line {'visible' if rows.size else 'missing'}    {rows.size:,} positive grid cells",
                f"Offset {fit['c'] * 1000:+.1f} mm    RMS fit {fit['residual_m'] * 1000:.1f} mm",
                steering,
                (f"YOLO score {detection['det_conf']:.2f}    Infer {detection['infer_ms']:.1f} ms"
                 if detection else "Classical brightness model"),
            ]),
            ("PROCESSING & CAMERA", [
                f"Vision {timing['vision_ms']:.1f} ms    Frame {frame_ms:.1f} ms",
                f"Update {self._fps:.1f} fps    Enhance {enhance_ms:.1f} ms",
                f"Camera pitch {camera_meta.get('pitch_deg', 0.0):+.1f} deg"
                f"    Roll {camera_meta.get('roll_deg', 0.0):+.1f} deg",
                "Amber curve: path fit    Green dot: detected line",
                "Mask shows white detections on black",
            ]),
        ]
        y = bar_h + h + 27
        for i, (heading, lines) in enumerate(groups):
            col_x = i * panel_w // len(groups) + x
            self._text(canvas, [heading], col_x, y, accent)
            self._text(canvas, lines, col_x, y + gap + 4, ink)
        controls = "   ".join(
            f"{i} {name} [{'on' if active else 'off'}]"
            for i, (name, active) in enumerate(zip(("Grid", "Path", "Dot"), self._overlays), 1)
        )
        self._text(canvas, [controls + "   S Save snapshot   Q/ESC End run"],
                   x, canvas.shape[0] - 12, muted)
        scale = float(cfg["panel_scale"])
        if abs(scale - 1.0) > 1e-6:
            canvas = cv2.resize(canvas, None, fx=scale, fy=scale)
        return canvas

    def _draw_path(self, camera, fit):
        bev = self.bev
        offsets = (fit["a"] * bev.d + fit["b"]) * bev.d + fit["c"]
        rows = np.arange(bev.rows)
        cols = (offsets - bev.lat[0]) / bev.res
        inside = (cols >= 0.0) & (cols <= bev.cols - 1)
        cols_safe = np.clip(cols, 0, bev.cols - 1)
        lo = np.floor(cols_safe).astype(int)
        hi = np.minimum(lo + 1, bev.cols - 1)
        fraction = cols_safe - lo
        valid = inside & bev.valid[rows, lo] & bev.valid[rows, hi]
        u = bev.u[rows, lo] + fraction * (bev.u[rows, hi] - bev.u[rows, lo])
        v = bev.v[rows, lo] + fraction * (bev.v[rows, hi] - bev.v[rows, lo])
        xy = np.rint(np.column_stack((u, v))).astype(np.int32)
        indices = np.flatnonzero(valid)
        for segment in np.split(indices, np.flatnonzero(np.diff(indices) > 1) + 1):
            if len(segment) > 1:
                cv2.polylines(camera, [xy[segment]], False, self._color("color_roi"),
                              2, cv2.LINE_AA)

    def _text(self, image, lines, x, y, colour):
        font = cv2.FONT_HERSHEY_SIMPLEX
        scale = float(self.cfg["font_scale"])
        thickness = int(self.cfg["font_thickness"])
        gap = max(16, int(self.cfg["line_spacing"]))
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
