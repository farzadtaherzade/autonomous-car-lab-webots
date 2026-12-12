#!/usr/bin/env python3
"""Development camera probe using the same calibrated pipeline as ``main``.

This is no longer an independent threshold/contour viewer. It reads the camera
mount from the Webots node tree, builds the same bird's-eye grid as the line
follower, and shows the same two-panel live window. It exists to inspect what
the driver actually sees, not to steer the car.

    PROBE_VIEWER=1 PROBE_STEPS=300 webots --mode=realtime worlds/test_track.wbt

Set the robot's ``controller`` field to ``camera_probe`` to use it.
"""

from __future__ import annotations

import math
import os
import sys
import time
from pathlib import Path

from controller import Robot

HERE = Path(__file__).resolve().parent
LF_DIR = HERE.parent / "line_follower"
sys.path.insert(0, str(LF_DIR))

import calibration  # noqa: E402
import line_follower as lf  # noqa: E402
import params as P  # noqa: E402
import perception as perception_lib  # noqa: E402
import viewer as viewer_lib  # noqa: E402


def find_camera_node(robot: Robot):
    """Return the first Camera child node, matching the driver's search."""
    root = robot.getSelf()
    children = root.getField("children")
    for index in range(children.getCount()):
        child = children.getMFNode(index)
        if child is not None and child.getTypeName() == "Camera":
            return child
    return None


def main() -> int:
    robot = Robot()
    timestep = int(robot.getBasicTimeStep())
    camera = robot.getDevice("front_camera")
    if camera is None:
        print("[probe] no front_camera device", file=sys.stderr)
        return 1
    camera.enable(timestep)

    camera_node = find_camera_node(robot)
    if camera_node is None:
        print("[probe] no Camera child node to calibrate", file=sys.stderr)
        return 1
    cam = calibration.measure(robot.getSelf(), camera_node)
    print(f"[probe] {calibration.describe(cam)}")

    focal = (P.CAMERA["width"] / 2.0) / math.tan(camera.getFov() / 2.0)
    bev = perception_lib.Birdseye(P.CAMERA, P.BIRDSEYE, rot=cam["rot"],
                                  mount=cam["mount"], height=cam["height"],
                                  focal=focal)
    prior = bev.row_prior(P.SEGMENTATION["far_row_prior"])
    meta = calibration.display_meta(cam)

    viewer = None
    if os.environ.get("PROBE_VIEWER", "1").lower() not in ("0", "false", "no"):
        viewer = viewer_lib.LiveViewer(
            (P.CAMERA["width"], P.CAMERA["height"]), P.VIEW)
        print("[probe] live viewer on · q/ESC stops · s saves a PNG")

    max_steps = int(os.environ.get("PROBE_STEPS", "0"))
    step = 0
    while robot.step(timestep) != -1:
        raw = camera.getImage()
        if raw is None:
            continue
        started = time.perf_counter()
        frame = lf.decode_image(raw)
        result = perception_lib.perceive(frame, bev, prior,
                                         P.SEGMENTATION, P.FIT)
        vision_ms = (time.perf_counter() - started) * 1000.0
        started = time.perf_counter()
        fit = result["fit"]
        if step % 20 == 0:
            print(f"[probe] step {step}: c {fit['c'] * 1000:+.1f} mm · "
                  f"a {fit['a']:+.4f} · conf {fit['confidence']:.3f} · "
                  f"resid {fit['residual_m'] * 1000:.2f} mm")
        if viewer is not None and viewer.show(
                frame, result, meta,
                {"vision_ms": vision_ms,
                 "frame_ms": (time.perf_counter() - started) * 1000.0}):
            break
        step += 1
        if max_steps and step >= max_steps:
            break

    if viewer is not None:
        viewer.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())
