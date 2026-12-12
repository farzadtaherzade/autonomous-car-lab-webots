"""Measure the camera mount from the simulator instead of trusting constants.

A hand-derived ``SFRotation`` is easy to get backwards, and a wrong mount is
invisible in the code but fatal for the bird's-eye warp. Because the controller
is a supervisor it can read the camera node's world pose and the robot's world
pose, and derive the mount directly:

    rot    columns are the camera axes (+X right, +Y up, +Z backward) in the
           robot frame
    mount  camera position in the robot frame, metres
    height robot origin's height above the floor (the ground plane in the robot
           frame is y = -height)

Webots has returned ``getOrientation`` values that can be read as rows or as
columns depending on how you think about it, so both readings are scored against
the one fact we know for certain - the camera sits forward of and above the
robot origin - and the reading that matches is used.
"""

from __future__ import annotations

import numpy as np

import params as P

EXPECTED_MOUNT = np.array(P.CAMERA["translation"])   # from the world generator

# دوربین Webots محور local +X را نگاه میکند. با CAM_ROLL=270 تصویر صاف میشود:
# راست تصویر = -Y محلی، بالای تصویر = +Z محلی. Birdseye چارچوب (راست، بالا، عقب)
# میخواهد； بنابراین محورها را قبل از وارپ کردن پیکسلها بازنویسی میکنیم.
# A Webots Camera looks along its local +X. With ``CAM_ROLL = 270 deg`` in the
# world generator the image arrives upright: image right is local -Y, image up
# is local +Z. Birdseye wants the OpenGL-style frame (right, up, backward), so
# rewrite the measured camera axes into that frame before warping pixels.
CAMERA_AXES = np.array([
    [0.0, 0.0, -1.0],   # right  = -camera Y
    [-1.0, 0.0, 0.0],   # up     = +camera Z
    [0.0, 1.0, 0.0],    # backward = -camera X
])


def _as_matrix(flat) -> np.ndarray:
    return np.asarray(flat, dtype=np.float64).reshape(3, 3)


def measure(robot_node, cam_node) -> dict:
    """Return the camera mount in the robot frame, plus the reading used."""
    p_robot = np.asarray(robot_node.getPosition(), dtype=np.float64)
    p_cam = np.asarray(cam_node.getPosition(), dtype=np.float64)
    m_robot = _as_matrix(robot_node.getOrientation())
    m_cam = _as_matrix(cam_node.getOrientation())

    candidates = []
    for name, r_robot, r_cam in (
        ("columns", m_robot, m_cam),
        ("rows", m_robot.T, m_cam.T),
    ):
        mount = r_robot.T @ (p_cam - p_robot)
        candidates.append((float(np.linalg.norm(mount - EXPECTED_MOUNT)),
                           name, r_robot, r_cam, mount))
    error, name, r_robot, r_cam, mount = min(candidates, key=lambda item: item[0])

    rot = r_robot.T @ r_cam @ CAMERA_AXES
    forward = -rot[:, 2]
    pitch = float(np.degrees(np.arctan2(-forward[1],
                                        float(np.hypot(forward[0], forward[2])))))
    return {
        "rot": rot,
        "mount": mount,
        "height": float(p_robot[1]),
        "pitch_deg": pitch,
        "reading": name,
        "mount_error_m": error,
        "forward": forward,
    }


def describe(cal: dict) -> str:
    right = cal["rot"][:, 0]
    up = cal["rot"][:, 1]
    forward = cal["forward"]
    # Roll of the image relative to the robot: the camera's right axis should
    # point along the robot's +Z. Its departure from that is the horizon tilt.
    roll = float(np.degrees(np.arctan2(right[1], right[2])))
    return (f"mount {np.round(cal['mount'], 3).tolist()} "
            f"pitch {cal['pitch_deg']:.1f} deg roll {roll:+.1f} deg "
            f"fwd {np.round(forward, 3).tolist()} up {np.round(up, 3).tolist()} "
            f"reading {cal['reading']} (offset error {cal['mount_error_m'] * 1000:.1f} mm)")


def display_meta(cal: dict) -> dict:
    """Camera numbers shown by the live viewer and the development probes.

    All camera-facing modules must use this helper so roll/yaw signs cannot
    drift between the driver and a probe. Roll uses the image right axis, the
    same convention as :func:`describe`.
    """
    right = cal["rot"][:, 0]
    forward = cal["forward"]
    return {
        "mount": [float(v) for v in cal["mount"]],
        "pitch_deg": float(cal["pitch_deg"]),
        "roll_deg": float(np.degrees(np.arctan2(right[1], right[2]))),
        "yaw_deg": float(np.degrees(np.arctan2(forward[2], forward[0]))),
        "reading": cal["reading"],
        "mount_error_m": float(cal["mount_error_m"]),
    }
