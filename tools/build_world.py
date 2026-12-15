#!/usr/bin/env python3
"""Generate the Webots world + centreline metadata for the autonomous car lab.

The map is data. Everything Webots needs lives in ``TRACK`` below: the nine
road segments that were authored by hand in the original world, plus the
geometry constants (lane width, line width, wheelbase, camera mount). Running

    python tools/build_world.py

writes two files:

    worlds/test_track.wbt        - the world Webots opens
    worlds/test_track.path.json  - the same centreline as machine-readable
                                   data, used by the controller for ground
                                   truth (progress + cross-track error)

Nothing is written unless the whole world builds, and ``--check`` builds it,
prints the summary and exits without touching the files.

Use ``--track s_curve`` to generate the separate S-curve tuning course.

Geometry conventions (Webots, coordinateSystem "NUE")
-----------------------------------------------------
* A ``rotation 0 1 0 a`` turns a box's local +X to ``(cos a, 0, -sin a)``,
  so a road segment of length L centred at (cx, cz) runs from
  ``(cx, cz) - L/2 * u`` to ``(cx, cz) + L/2 * u`` with ``u = (cos a, -sin a)``.
* Robot frame: +X forward, +Y up, +Z to the right. The two drive wheels sit
  at x = -WHEEL_X, z = +/- TRACK_WIDTH / 2, and a frictionless skid ball at
  the front keeps the body level.
* The camera looks along its local +X (a stock Webots Camera with no rotation
  looks forward along +X). The mount below tilts that axis down at ``CAM_PITCH``;
  ``calibration.CAMERA_AXES`` in the controller says which local axes are image
  right and image up.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "controllers" / "line_follower"))
import params as P  # noqa: E402

# --------------------------------------------------------------------------
# The map. These nine segments are the hand-authored lap from the original
# world, unchanged in position and heading: (centre_x, centre_z, yaw, length).
# --------------------------------------------------------------------------
SEGMENTS: list[tuple[float, float, float, float]] = [
    (-3.15, 0.575, 1.570796, 3.61),
    (-2.90, -1.575, 0.982794, 0.9614),
    (-1.95, -1.950, 0.000000, 1.46),
    (-0.725, -1.425, -0.785398, 1.5449),
    (-0.20, -0.175, -1.570796, 1.51),
    (0.275, 1.025, -0.785398, 1.4035),
    (1.65, 1.500, 0.000000, 1.86),
    (2.85, 1.200, 0.785398, 0.9085),
    (3.15, -0.325, 1.570796, 2.51),
]

# مقادیر هندسی از .env میآیند؛ جدول SEGMENTS همان نقشه دستنویس است و بهصورت
# لیست ساختاریافته در کد میماند (نه عدد تکرارشده درون توابع).
ARENA_X = P.WORLD["arena_x"]      # floor size along x (metres)
ARENA_Z = P.WORLD["arena_z"]      # floor size along z
FLOOR_THICKNESS = 0.05

ROAD_WIDTH = P.WORLD["road_width"]
LINE_WIDTH = P.WORLD["line_width"]
ROAD_TOP = P.WORLD["road_top"]
ROAD_THICKNESS = P.WORLD["road_thickness"]
LINE_THICKNESS = P.WORLD["line_thickness"]
LINE_TOP = ROAD_TOP + 0.0006

# Vehicle -------------------------------------------------------------------
BODY_LENGTH = P.WORLD["body_length"]
BODY_HEIGHT = P.WORLD["body_height"]
BODY_WIDTH = P.WORLD["body_width"]
WHEEL_RADIUS = P.WORLD["wheel_radius"]
WHEEL_WIDTH = P.WORLD["wheel_width"]
WHEEL_X = -0.08         # wheels slightly behind centre so the skid preloads
TRACK_WIDTH = P.WORLD["track_width"]
SKID_X = P.WORLD["skid_x"]
SKID_RADIUS = P.WORLD["skid_radius"]
# Wheel axle sits just below the body centre; ride height follows from that so
# the wheel rims touch the floor and the skid ball just grazes it.
WHEEL_Y = P.WORLD["wheel_y"]
RIDE_HEIGHT = WHEEL_RADIUS - WHEEL_Y
SKID_Y = SKID_RADIUS - RIDE_HEIGHT

# Camera --------------------------------------------------------------------
CAM_X = P.WORLD["cam_x"]
CAM_Y = P.WORLD["cam_y"]
# دوربین Webots محور +X محلی را نگاه میکند؛ ۴۰ درجه به پایین و چرخش ۲۷۰ درجه
# دور محور نوری تصویر را صاف و رو به جلو میدهد (علت مشکل قدیمی دوربین).
CAM_PITCH = math.radians(P.WORLD["cam_pitch_deg"])
CAM_ROLL = math.radians(P.WORLD["cam_roll_deg"])
CAM_HFOV = math.radians(P.WORLD["cam_hfov_deg"])
CAM_WIDTH = P.WORLD["cam_width"]
CAM_HEIGHT = P.WORLD["cam_height"]

# Where the car starts: just inside the first segment, heading down it.
START_X = P.WORLD["start_x"]
START_Z = P.WORLD["start_z"]
START_YAW = P.WORLD["start_yaw"]

BASIC_TIMESTEP_MS = P.WORLD["timestep_ms"]
MOTOR_MAX_VELOCITY = P.WORLD["motor_max_velocity"]
MOTOR_MAX_TORQUE = P.WORLD["motor_max_torque"]

OBSTACLES = [
    # (x, z, size, colour, name) - the two boxes from the original world,
    # nudged off the racing line so a first lap is possible, still on the road.
    (-2.15, -0.90, 0.22, (0.85, 0.12, 0.08), "obstacle_red"),
    # جعبه نارنجی را به لبه جاده منتقل کردیم: در موقعت قبلی فاصلهٔ جانبی آن
    # ۰٫۲۵۲ متر و کمتر از ۰٫۲۶ متر موردنیاز بدنهٔ ماشین بود و عبور کامل را مسدود میکرد.
    (0.20, 1.65, 0.24, (0.95, 0.55, 0.05), "obstacle_orange"),
]


# --------------------------------------------------------------------------
# small maths helpers
# --------------------------------------------------------------------------
def fmt(value: float, digits: int = 6) -> str:
    """Format a float without trailing zeros or a negative zero."""
    text = f"{value:.{digits}f}".rstrip("0").rstrip(".")
    if text in ("", "-0"):
        return "0"
    return text


def vec(values) -> str:
    return " ".join(fmt(float(v)) for v in values)


def segment_axis(yaw: float) -> tuple[float, float]:
    """Unit vector a `rotation 0 1 0 yaw` sends local +X to, in (x, z).

    The nine authored segments only chain together end-to-end under this sign,
    which is what pins the convention down (worst joint gap 57 mm).
    """
    return math.cos(yaw), -math.sin(yaw)


def segment_ends(x: float, z: float, yaw: float, length: float):
    ux, uz = segment_axis(yaw)
    h = length / 2.0
    return (x - h * ux, z - h * uz), (x + h * ux, z + h * uz)


def rot_x(angle: float):
    c, s = math.cos(angle), math.sin(angle)
    return [[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]]


def rot_y(angle: float):
    c, s = math.cos(angle), math.sin(angle)
    return [[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]]


def rot_z(angle: float):
    c, s = math.cos(angle), math.sin(angle)
    return [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]


def mat_mul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def axis_angle(r) -> tuple[float, float, float, float]:
    """Convert a 3x3 rotation matrix to Webots' SFRotation form."""
    trace = r[0][0] + r[1][1] + r[2][2]
    angle = math.acos(max(-1.0, min(1.0, (trace - 1.0) / 2.0)))
    if angle < 1e-9:
        return 0.0, 0.0, 1.0, 0.0
    if abs(math.pi - angle) < 1e-6:
        # 180 deg: pull the axis out of the symmetric part.
        axis = [
            math.sqrt(max(0.0, (r[0][0] + 1.0) / 2.0)),
            math.sqrt(max(0.0, (r[1][1] + 1.0) / 2.0)),
            math.sqrt(max(0.0, (r[2][2] + 1.0) / 2.0)),
        ]
        return axis[0], axis[1], axis[2], angle
    scale = 1.0 / (2.0 * math.sin(angle))
    axis = [
        (r[2][1] - r[1][2]) * scale,
        (r[0][2] - r[2][0]) * scale,
        (r[1][0] - r[0][1]) * scale,
    ]
    return axis[0], axis[1], axis[2], angle


def camera_rotation() -> tuple[float, float, float, float]:
    """Look forward, then pitch down: camera +X -> (cos p, -sin p, 0).

    The camera's local +X is its optical axis, so the mount is a single tilt
    about the robot's +Z (right) axis. The image right/up axes are the camera's
    local +/-Z and +/-Y; which signs is recorded in the controller, not here.
    """
    return axis_angle(mat_mul(rot_z(-CAM_PITCH), rot_x(CAM_ROLL)))


# --------------------------------------------------------------------------
# centreline: ordered polyline through the segment joints
# --------------------------------------------------------------------------
def circuit_segments():
    # Smooth lane changes with tangent semicircles at either end.
    points = [(-4, -1.6)]
    for direction in (1, -1):
        for i in range(1, 61):
            t = i / 60
            wave = math.sin(math.pi*t)**2 * math.sin((4 if direction == 1 else 3)*math.pi*t)
            points.append((direction*(8*t-4), direction*(-1.6 + 0.39*wave)))
        for i in range(1, 33):
            a = math.pi*i/32
            points.append((direction*(4+1.6*math.sin(a)), -direction*1.6*math.cos(a)))
    return [((x+u)/2, (z+v)/2, math.atan2(z-v, u-x), math.hypot(u-x,v-z))
            for (x,z),(u,v) in zip(points,points[1:])]


def s_curve_segments():
    """Three smooth lane changes with a straight approach and exit."""
    points = [(-10.8, -3.0), (-9.1, -3.0)]
    for end_x, end_z in [(-3.1, 1.0), (3.1, -1.8), (9.1, 2.8)]:
        start_x, start_z = points[-1]
        for i in range(1, 31):
            t = i / 30
            blend = t**3 * (10 + t * (-15 + 6 * t))
            points.append((start_x + (end_x - start_x) * t,
                           start_z + (end_z - start_z) * blend))
    points.append((10.8, 2.8))
    return [
        ((x0 + x1) / 2, (z0 + z1) / 2, math.atan2(z0 - z1, x1 - x0),
         math.hypot(x1 - x0, z1 - z0))
        for (x0, z0), (x1, z1) in zip(points, points[1:])
    ]


def build_centreline(segments=SEGMENTS):
    """Return (points, course_length, joints, terminal_gap).

    Each segment is a straight run; consecutive segments meet within a couple
    of centimetres (they were authored by dragging), so the polyline uses the
    midpoint of each pair of near-coincident endpoints as the joint.

    The pavement does NOT close: the last segment ends 7.4 m away from where
    the first one starts, so this is an open course, not a lap. The controller
    drives to the end and the supervisor resets the car to the start.
    """
    ends = [segment_ends(*seg) for seg in segments]
    points: list[tuple[float, float]] = [ends[0][0]]
    joints = []
    for i, ((p0, p1), (q0, q1)) in enumerate(zip(ends, ends[1:])):
        gap = math.dist(p1, q0)
        joint = ((p1[0] + q0[0]) / 2.0, (p1[1] + q0[1]) / 2.0)
        points.append(joint)
        joints.append((i, gap))
        if gap > P.WORLD["joint_gap_max"]:
            # Too far apart to be one joint: keep both ends so the polyline
            # still follows the authored pavement instead of cutting a corner.
            points.append(q0)
    points.append(ends[-1][1])
    course_length = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
    terminal_gap = math.dist(ends[-1][1], ends[0][0])
    return points, course_length, joints, terminal_gap


# --------------------------------------------------------------------------
# world fragments
# --------------------------------------------------------------------------
def world_info() -> str:
    return (
        "WorldInfo {\n"
        f"  basicTimeStep {BASIC_TIMESTEP_MS}\n"
        '  coordinateSystem "NUE"\n'
        "  contactProperties [\n"
        '    ContactProperties { material1 "road" material2 "wheel"\n'
        "      coulombFriction [ 1.5 ]\n"
        "    }\n"
        '    ContactProperties { material1 "road" material2 "body"\n'
        "      coulombFriction [ 0.05 ]\n"
        "    }\n"
        '    ContactProperties { material1 "road" material2 "obstacle"\n'
        "      coulombFriction [ 0.8 ]\n"
        "    }\n"
        "  ]\n"
        "}\n"
    )


def viewpoint(wide=False) -> str:
    # TexturedBackground* are PROTOs that are not installed here, and Webots
    # refuses to load a world that references a missing PROTO. The built-in
    # Background + DirectionalLight give the same flat lab lighting with no
    # external assets, and no shadows to confuse the line model.
    position = ("2.66 33.21 35.06" if wide else
                "1.06384707305162 13.2849259019914 14.025676514940514")
    return (
        "Viewpoint {\n"
        "  fieldOfView 0.9\n"
        "  orientation -0.7448335953296001 0.6412159602084481 0.1845670816866848 2.543073928436144\n"
        f"  position {position}\n"
        "}\n"
        "Background {\n"
        "  skyColor [ 0.22 0.26 0.33 ]\n"
        "}\n"
        "DirectionalLight {\n"
        "  direction -0.3 -1 -0.4\n"
        "  intensity 1.4\n"
        "  ambientIntensity 0.55\n"
        "  castShadows FALSE\n"
        "}\n"
    )


def floor(arena=(ARENA_X, ARENA_Z)) -> str:
    arena_x, arena_z = arena
    return (
        "Solid {\n"
        f"  translation 0 {fmt(-FLOOR_THICKNESS / 2)} 0\n"
        "  children [\n"
        "    Shape {\n"
        "      appearance PBRAppearance {\n"
        "        baseColor 0.94 0.94 0.94\n"
        "        roughness 1\n"
        "      }\n"
        "      geometry Box {\n"
        f"        size {fmt(arena_x)} {fmt(FLOOR_THICKNESS)} {fmt(arena_z)}\n"
        "      }\n"
        "    }\n"
        "  ]\n"
        '  contactMaterial "road"\n'
        "  boundingObject Box {\n"
        f"    size {fmt(arena_x)} {fmt(FLOOR_THICKNESS)} {fmt(arena_z)}\n"
        "  }\n"
        "  locked TRUE\n"
        "}\n"
    )


def decal(x: float, z: float, yaw: float, length: float, width: float,
          top: float, thickness: float, colour, name: str) -> str:
    """A physics-free strip lying flush on the floor."""
    r, g, b = colour
    return (
        "Solid {\n"
        f"  translation {fmt(x)} {fmt(top - thickness / 2)} {fmt(z)}\n"
        f"  rotation 0 1 0 {fmt(yaw)}\n"
        "  children [\n"
        "    Shape {\n"
        "      appearance PBRAppearance {\n"
        f"        baseColor {fmt(r)} {fmt(g)} {fmt(b)}\n"
        "        roughness 1\n"
        "        metalness 0\n"
        "      }\n"
        "      geometry Box {\n"
        f"        size {fmt(length)} {fmt(thickness)} {fmt(width)}\n"
        "      }\n"
        "    }\n"
        "  ]\n"
        f'  name "{name}"\n'
        "  locked TRUE\n"
        "}\n"
    )


def start_line(x: float, z: float, yaw: float) -> str:
    """Checker strip spanning the road, so laps are visible from the Viewpoint."""
    checks = 8
    width = ROAD_WIDTH / checks
    out = []
    for i in range(checks):
        lateral = -ROAD_WIDTH / 2 + width * (i + 0.5)
        colour = (0.02, 0.02, 0.02) if i % 2 == 0 else (0.98, 0.98, 0.98)
        # local z offset, rotated into world by the segment heading
        ux, uz = segment_axis(yaw)
        cx, cz = x - uz * lateral, z - ux * lateral
        out.append(
            decal(cx, cz, yaw, 0.08, width, ROAD_TOP + 0.0002, 0.0004,
                  colour, f"start_check_{i}")
        )
    return "".join(out)


def obstacles() -> str:
    out = []
    for x, z, size, colour, name in OBSTACLES:
        r, g, b = colour
        out.append(
            "Solid {\n"
            f"  translation {fmt(x)} {fmt(size / 2 + ROAD_TOP)} {fmt(z)}\n"
            "  children [\n"
            "    Shape {\n"
            "      appearance PBRAppearance {\n"
            f"        baseColor {fmt(r)} {fmt(g)} {fmt(b)}\n"
            "        roughness 0.8\n"
            "      }\n"
            "      geometry Box {\n"
            f"        size {fmt(size)} {fmt(size)} {fmt(size)}\n"
            "      }\n"
            "    }\n"
            "  ]\n"
            f'  name "{name}"\n'
            '  contactMaterial "obstacle"\n'
            "  boundingObject Box {\n"
            f"    size {fmt(size)} {fmt(size)} {fmt(size)}\n"
            "  }\n"
            "  physics Physics {\n"
            f"    mass {fmt(P.WORLD['obstacle_mass'])}\n"
            "  }\n"
            "}\n"
        )
    return "".join(out)


def wheel(name: str, z: float) -> str:
    return (
        "    HingeJoint {\n"
        "      jointParameters HingeJointParameters {\n"
        # Axis -Z so a POSITIVE motor velocity rolls forward. With +Z the
        # contact-point torque drives the car in reverse, which is exactly the
        # bug that made the first drive run crawl off the back of the track.
        f"        axis 0 0 -1\n"
        f"        anchor {fmt(WHEEL_X)} {fmt(WHEEL_Y)} {fmt(z)}\n"
        "      }\n"
        "      device [\n"
        "        RotationalMotor {\n"
        f'          name "{name}"\n'
        f"          maxVelocity {fmt(MOTOR_MAX_VELOCITY)}\n"
        f"          maxTorque {fmt(MOTOR_MAX_TORQUE)}\n"
        "        }\n"
        "      ]\n"
        "      endPoint Solid {\n"
        f"        translation {fmt(WHEEL_X)} {fmt(WHEEL_Y)} {fmt(z)}\n"
        "        rotation 1 0 0 1.5707963\n"
        "        children [\n"
        "          Shape {\n"
        "            appearance PBRAppearance {\n"
        "              baseColor 0.1 0.1 0.1\n"
        "              roughness 1\n"
        "            }\n"
        "            geometry Cylinder {\n"
        f"              height {fmt(WHEEL_WIDTH)}\n"
        f"              radius {fmt(WHEEL_RADIUS)}\n"
        "            }\n"
        "          }\n"
        "        ]\n"
        f'        name "wheel_{name.split("_")[0]}"\n'
        '        contactMaterial "wheel"\n'
        "        boundingObject Cylinder {\n"
        f"          height {fmt(WHEEL_WIDTH)}\n"
        f"          radius {fmt(WHEEL_RADIUS)}\n"
        "        }\n"
        "        physics Physics {\n"
        f"          mass {fmt(P.WORLD['wheel_mass'])}\n"
        "        }\n"
        "      }\n"
        "    }\n"
    )


def robot(start=(START_X, START_Z, START_YAW), path_argument=None) -> str:
    ax, ay, az, angle = camera_rotation()
    start_x, start_z, start_yaw = start
    controller_args = ""
    if path_argument is not None:
        controller_args = f"  controllerArgs [ \"--path-json\" {json.dumps(path_argument)} ]\n"
    return (
        # R2027a has no standalone Supervisor node any more: a supervisor is a
        # Robot with `supervisor TRUE`, which is what the controller needs to
        # read its own ground-truth pose.
        "Robot {\n"
        "  supervisor TRUE\n"
        f"  translation {fmt(start_x)} {fmt(RIDE_HEIGHT)} {fmt(start_z)}\n"
        f"  rotation 0 1 0 {fmt(start_yaw)}\n"
        "  children [\n"
        "    Shape {\n"
        "      appearance PBRAppearance {\n"
        "        baseColor 0.08 0.22 0.75\n"
        "        roughness 0.65\n"
        "      }\n"
        "      geometry Box {\n"
        f"        size {fmt(BODY_LENGTH)} {fmt(BODY_HEIGHT)} {fmt(BODY_WIDTH)}\n"
        "      }\n"
        "    }\n"
        # The skid needs its own Solid: a bounding-object Group only accepts
        # geometry, so a Transform inside it is silently dropped by Webots and
        # the front of the car ends up unsupported.
        "    Solid {\n"
        f"      translation {fmt(SKID_X)} {fmt(SKID_Y)} 0\n"
        "      children [\n"
        "        Shape {\n"
        "          appearance PBRAppearance {\n"
        "            baseColor 0.2 0.2 0.2\n"
        "          }\n"
        "          geometry Sphere {\n"
        f"            radius {fmt(SKID_RADIUS)}\n"
        "          }\n"
        "        }\n"
        "      ]\n"
        '      name "skid"\n'
        '      contactMaterial "body"\n'
        "      boundingObject Sphere {\n"
        f"        radius {fmt(SKID_RADIUS)}\n"
        "      }\n"
        "      physics Physics {\n"
        f"        mass {fmt(P.WORLD['skid_mass'])}\n"
        "      }\n"
        "    }\n"
        "    Camera {\n"
        f"      translation {fmt(CAM_X)} {fmt(CAM_Y)} 0\n"
        f"      rotation {vec((ax, ay, az, angle))}\n"
        '      name "front_camera"\n'
        f"      fieldOfView {fmt(CAM_HFOV)}\n"
        f"      width {CAM_WIDTH}\n"
        f"      height {CAM_HEIGHT}\n"
        "      near 0.02\n"
        "      far 20\n"
        "      antiAliasing TRUE\n"
        "    }\n"
        + wheel("left_motor", -TRACK_WIDTH / 2)
        + wheel("right_motor", TRACK_WIDTH / 2)
        + "  ]\n"
        '  name "vision_test_vehicle"\n'
        '  contactMaterial "body"\n'
        "  boundingObject Box {\n"
        f"    size {fmt(BODY_LENGTH)} {fmt(BODY_HEIGHT)} {fmt(BODY_WIDTH)}\n"
        "  }\n"
        "  physics Physics {\n"
        f"    mass {fmt(P.WORLD['body_mass'])}\n"
        "  }\n"
        '  controller "line_follower"\n'
        + controller_args
        + "}\n"
    )


def build_world(segments=SEGMENTS, start=(START_X, START_Z, START_YAW), *,
                path_argument=None, decal_overlap=0.0, include_obstacles=True,
                wide_arena=None) -> str:
    parts = ["#VRML_SIM R2027a utf8\n\n"]
    parts.append(world_info())
    parts.append(viewpoint(wide=wide_arena is not None))
    parts.append(floor(wide_arena) if wide_arena else floor())
    # A small overlap bridges the edges of rectangular decals on short curves.
    for i, (x, z, yaw, length) in enumerate(segments):
        parts.append(
            decal(x, z, yaw, length + decal_overlap, ROAD_WIDTH, ROAD_TOP, ROAD_THICKNESS,
                  (0.78, 0.78, 0.78), f"road_segment_{i}")
        )
    for i, (x, z, yaw, length) in enumerate(segments):
        parts.append(
            decal(x, z, yaw, length + decal_overlap, LINE_WIDTH, LINE_TOP, LINE_THICKNESS,
                  (0.015, 0.015, 0.015), f"black_line_{i}")
        )
    parts.append(start_line(*start))
    if include_obstacles:
        parts.append(obstacles())
    parts.append(robot(start, path_argument))
    return "".join(parts)


def path_document(points, course_length, terminal_gap, world_path, start, note) -> dict:
    return {
        "world": world_path,
        "loop": False,
        "note": note,
        "course_length_m": round(course_length, 4),
        "terminal_gap_m": round(terminal_gap, 4),
        "road_width_m": ROAD_WIDTH,
        "line_width_m": LINE_WIDTH,
        "points": [[round(x, 5), round(z, 5)] for x, z in points],
        "start": dict(zip(("x", "z", "yaw"), start)),
        "vehicle": {
            "wheel_x": WHEEL_X,
            "track_width_m": TRACK_WIDTH,
            "wheel_radius_m": WHEEL_RADIUS,
            "ride_height_m": round(RIDE_HEIGHT, 4),
        },
        "camera": {
            "translation": [CAM_X, CAM_Y, 0.0],
            "pitch_deg": round(math.degrees(CAM_PITCH), 3),
            "hfov_deg": round(math.degrees(CAM_HFOV), 3),
            "width": CAM_WIDTH,
            "height": CAM_HEIGHT,
            "mount_height_m": round(RIDE_HEIGHT + CAM_Y, 4),
        },
    }


def main() -> int:
    here = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--track", choices=("test_track", "s_curve", "circuit"), default="test_track")
    parser.add_argument("--out", type=Path, help="override worlds/<track>.wbt")
    parser.add_argument("--path-out", type=Path, default=None,
                        help="centreline JSON (default: alongside the world)")
    parser.add_argument("--check", action="store_true",
                        help="build and validate without writing")
    args = parser.parse_args()

    out = args.out or here / "worlds" / f"{args.track}.wbt"
    path_out = args.path_out or out.with_suffix(".path.json")
    new_track = args.track == "s_curve"
    segments = s_curve_segments() if new_track else SEGMENTS
    start = (-10.55, -3.0, 0.0) if new_track else (START_X, START_Z, START_YAW)
    wide_arena = (26.0, 12.0) if new_track else None
    loop = args.track == "circuit"
    if loop:
        new_track = True
        segments = circuit_segments()
        start = (-4.0, -1.6, 0.0)
        wide_arena = (15.0, 9.0)
    points, course_length, joints, terminal_gap = build_centreline(segments)
    path_ref = path_out.resolve()
    if path_ref.is_relative_to(here):
        path_ref = path_ref.relative_to(here)
    world = build_world(segments, start,
                        path_argument=path_ref.as_posix() if new_track else None,
                        decal_overlap=0.045 if new_track else 0.0,
                        include_obstacles=not new_track, wide_arena=wide_arena)

    # --- validation ------------------------------------------------------
    balance = world.count("{") - world.count("}")
    if balance:
        raise SystemExit(f"generated world has unbalanced braces ({balance:+d})")
    if "controller \"line_follower\"" not in world:
        raise SystemExit("generated world has no line_follower controller")
    worst_gap = max(gap for _, gap in joints)
    if worst_gap > P.WORLD["validation_gap_max"]:
        raise SystemExit(f"centreline has a {worst_gap:.2f} m gap - check SEGMENTS")
    if not loop and terminal_gap < P.WORLD["terminal_gap_min"]:
        raise SystemExit("centreline closes into a loop - set loop=True in path data")

    print(f"segments      : {len(segments)}")
    print(f"nodes/braces  : {world.count('{')} balanced")
    print(f"centreline    : {len(points)} points, {course_length:.2f} m course")
    print(f"segment joints: worst gap {worst_gap * 1000:.1f} mm")
    print(f"terminal gap  : {terminal_gap:.2f} m")
    print(f"start pose    : ({start[0]:.2f}, {start[1]:.2f}) yaw {start[2]:.2f} rad")

    if args.check:
        print("check only - nothing written")
        return 0

    out.parent.mkdir(parents=True, exist_ok=True)
    path_out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(world, encoding="utf-8")
    print(f"wrote         : {out}")
    world_ref = out.resolve()
    if world_ref.is_relative_to(here):
        world_ref = world_ref.relative_to(here)
    note = ("long open course with three lane changes" if new_track else
            "open course: the pavement ends 7.4 m from where it starts")
    document = path_document(points, course_length, terminal_gap,
                             world_ref.as_posix(), start, note)
    if wide_arena:
        document["arena_size_m"] = list(wide_arena)
        document["live_tuning"] = True
    if loop:
        document.update(loop=True, note="Continuous technical circuit")
    path_out.write_text(json.dumps(document, indent=2), encoding="utf-8")
    print(f"wrote         : {path_out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
