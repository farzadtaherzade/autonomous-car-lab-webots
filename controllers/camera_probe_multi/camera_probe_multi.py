#!/usr/bin/env python3
"""Capture frames from several probe cameras using ``main`` conventions.

This probe is for checking camera ``SFRotation`` values in custom worlds. It
keeps the original purpose — one PPM per camera — but now decodes Webots BGRA
frames exactly like ``line_follower.decode_image`` and can show one calibrated
bird's-eye view with the shared live viewer.

    PROBE_VIEWER=1 PROBE_OUT=logs/probe webots --mode=realtime worlds/<probe>.wbt
"""

from __future__ import annotations

import math
import os
import sys
import time
from pathlib import Path

from controller import Robot
import numpy as np

HERE = Path(__file__).resolve().parent
LF_DIR = HERE.parent / "line_follower"
sys.path.insert(0, str(LF_DIR))

import calibration  # noqa: E402
import params as P  # noqa: E402
import perception as perception_lib  # noqa: E402
import viewer as viewer_lib  # noqa: E402

OUT = os.environ.get("PROBE_OUT", "logs/probe")
NAMES = [name for name in os.environ.get(
    "PROBE_CAMERAS", "cam1,cam2,cam3,cam4").split(",") if name]
CAPTURES = (12, 240)
# Webots has shipped both BGRA and RGBA buffers; like the driver we drop the
# alpha byte and keep the three colour channels in their native order.
CHANNELS = 4


def write_ppm(path: str, rgb: np.ndarray) -> None:
    height, width = rgb.shape[:2]
    header = "P6\n{} {}\n255\n".format(width, height).encode("ascii")
    with open(path, "wb") as handle:
        handle.write(header)
        handle.write(np.clip(rgb, 0, 255).astype(np.uint8).tobytes())


def find_camera_node(robot: Robot, name: str):
    """Find the Camera node whose ``name`` field matches the Webots device."""
    root = robot.getSelf()
    children = root.getField("children")
    for index in range(children.getCount()):
        child = children.getMFNode(index)
        if child is None or child.getTypeName() != "Camera":
            continue
        field = child.getField("name")
        if field is not None and field.getSFString() == name:
            return child
    return None


def main() -> int:
    robot = Robot()
    timestep = int(robot.getBasicTimeStep())
    cameras = {}
    for name in NAMES:
        device = robot.getDevice(name)
        if device is not None:
            device.enable(timestep)
            cameras[name] = device
    print(f"[probe] cameras: {sorted(cameras)}")
    if not cameras:
        return 0
    os.makedirs(OUT, exist_ok=True)

    viewer_name = os.environ.get("PROBE_VIEWER_CAMERA", "")
    if viewer_name and viewer_name not in cameras:
        print(f"[probe] viewer camera {viewer_name!r} not found", file=sys.stderr)
        viewer_name = ""
    viewer = None
    bev = None
    prior = None
    meta = {}
    if viewer_name:
        device = cameras[viewer_name]
        node = find_camera_node(robot, viewer_name)
        if node is not None:
            cal = calibration.measure(robot.getSelf(), node)
            meta = calibration.display_meta(cal)
            focal = (device.getWidth() / 2.0) / math.tan(device.getFov() / 2.0)
            bev = perception_lib.Birdseye(
                dict(P.CAMERA, width=device.getWidth(), height=device.getHeight()),
                P.BIRDSEYE, rot=cal["rot"], mount=cal["mount"],
                height=cal["height"], focal=focal)
            prior = bev.row_prior(P.SEGMENTATION["far_row_prior"])
            print(f"[probe] {viewer_name}: {calibration.describe(cal)}")
            viewer = viewer_lib.LiveViewer(bev, P.VIEW)
            print(f"[probe] live viewer on {viewer_name} · q/ESC stops · s saves a PNG")

    step = 0
    for capture in CAPTURES:
        while step < capture:
            if robot.step(timestep) == -1:
                if viewer is not None:
                    viewer.close()
                return 0
            step += 1
        for name, camera in cameras.items():
            raw = camera.getImage()
            if raw is None:
                print(f"[probe] {name}: no image")
                continue
            frame = np.frombuffer(raw, dtype=np.uint8).reshape(
                camera.getHeight(), camera.getWidth(), CHANNELS)[:, :, :3]
            path = os.path.join(OUT, f"{name}_s{capture}.ppm")
            write_ppm(path, frame)
            lum = frame.astype(np.float32).mean(axis=2)
            print(f"[probe] {name} step {capture}: mean {lum.mean():.1f} "
                  f"dark<40 {(lum < 40).mean() * 100:.1f}% "
                  f"colours {len(np.unique(frame.reshape(-1, 3), axis=0))} -> {path}")
            if viewer is not None and name == viewer_name and bev is not None:
                started = time.perf_counter()
                result = perception_lib.perceive(frame, bev, prior,
                                                 P.SEGMENTATION, P.FIT)
                vision_ms = (time.perf_counter() - started) * 1000.0
                if viewer.show(frame, result, meta,
                               {"vision_ms": vision_ms,
                                "frame_ms": max(vision_ms, 0.001)}):
                    viewer.close()
                    return 0

    if viewer is not None:
        viewer.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
