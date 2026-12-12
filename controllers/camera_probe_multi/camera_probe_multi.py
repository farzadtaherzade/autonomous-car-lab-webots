"""Capture one frame from every probe camera and report basic statistics.

A development probe, not part of the line follower: mount several ``Camera``
nodes in a world, set this controller on the robot, and it dumps one PPM per
camera. It exists because working out which ``SFRotation`` really aims a Webots
camera forward-and-down is easier from pictures than from matrix algebra.

    mkdir -p logs/probe
    PROBE_OUT=$PWD/logs/probe webots --mode=realtime worlds/<probe>.wbt
"""

from __future__ import annotations

import os
import sys

from controller import Robot
import numpy as np

OUT = os.environ.get("PROBE_OUT", "logs/probe")
NAMES = [f"cam{i}" for i in range(1, 5)]
# The first frames after enabling a camera can still be the pre-camera render,
# so the later capture is the one to trust.
CAPTURES = (12, 240)


def write_ppm(path: str, rgb: np.ndarray) -> None:
    height, width = rgb.shape[:2]
    header = "P6\n{} {}\n255\n".format(width, height).encode("ascii")
    with open(path, "wb") as handle:
        handle.write(header)
        handle.write(np.clip(rgb, 0, 255).astype(np.uint8).tobytes())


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

    step = 0
    for capture in CAPTURES:
        while step < capture:
            if robot.step(timestep) == -1:
                return 0
            step += 1
        for name, camera in cameras.items():
            raw = camera.getImage()
            if raw is None:
                print(f"[probe] {name}: no image")
                continue
            # R2027a hands out BGRA bytes; keep the first three as BGR.
            frame = np.frombuffer(raw, dtype=np.uint8).reshape(
                camera.getHeight(), camera.getWidth(), 4)[:, :, :3]
            path = os.path.join(OUT, f"{name}_s{capture}.ppm")
            write_ppm(path, frame)
            lum = frame.astype(np.float32).mean(axis=2)
            print(f"[probe] {name} step {capture}: mean {lum.mean():.1f} "
                  f"dark<40 {(lum < 40).mean() * 100:.1f}% "
                  f"colours {len(np.unique(frame.reshape(-1, 3), axis=0))} -> {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
