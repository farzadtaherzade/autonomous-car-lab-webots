#!/usr/bin/env python3
"""Render a YOLO-segmentation dataset of the lab track from its own geometry.

Every image is a camera view from a random pose along the centreline, and every
label is generated from the same scene description, so the masks are exact.
The renderer uses the camera convention the fixed world generator now uses:
Webots cameras look along local +X, with image right = -Y and image up = +Z.

    python tools/make_synth_data.py
    python tools/make_synth_data.py --train 1200 --val 200 --seed 7

Writes ``datasets/line_synth/{images,labels}/{train,val}`` and ``data.yaml``.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "controllers" / "line_follower"))

import build_world as world  # noqa: E402
import params as P           # noqa: E402
from track import Course     # noqa: E402

PATH_JSON = P.PATHS["path_json"]
DATA = P.PATHS["dataset_dir"]

# رندر نیمی از وضوح دوربین: خط ۴۵ میلیمتری هنوز دهها پیکسل است و تولید دیتاست
# سریعتر تمام میشود. همۀ اعداد از .env خوانده میشوند.
WIDTH, HEIGHT = P.DATASET["render_w"], P.DATASET["render_h"]
OUTPUT_WIDTH, OUTPUT_HEIGHT = P.DATASET["output_w"], P.DATASET["output_h"]
FOV = math.radians(P.DATASET["fov_deg"])
FOCAL = (WIDTH / 2.0) / math.tan(FOV / 2.0)
CX, CY = WIDTH / 2.0, HEIGHT / 2.0

# کلاس پسزمینه حتماً باید شناسهٔ جداگانه داشته باشد؛ استفاده مجدد از کلاس خط
# باعث شد آسمان بهعنوان خط برچسب بخورد و مدل یاد بگیرد کل تصویر را خط ببیند.
LINE, ROAD, OBSTACLE, BACKGROUND = (P.DATASET["class_line"], P.DATASET["class_road"],
                                    P.DATASET["class_obstacle"],
                                    P.DATASET["class_background"])
COLOURS = {
    LINE: tuple(P.DATASET["color_line"]),
    ROAD: tuple(P.DATASET["color_road"]),
    OBSTACLE: tuple(P.DATASET["color_obstacle"]),
}
FLOOR = tuple(P.DATASET["color_floor"])
SKY = tuple(P.DATASET["color_sky"])
ORANGE = tuple(P.DATASET["color_orange"])

# --- camera mount, mirroring build_world.py --------------------------------
PITCH = math.radians(P.WORLD["cam_pitch_deg"])
ROLL = math.radians(P.WORLD["cam_roll_deg"])
MOUNT = np.array([world.CAM_X, world.CAM_Y, 0.0])


def rot_y(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rot_z(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def rot_x(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]])


def camera_frame(yaw: float, pitch: float = PITCH, roll: float = ROLL):
    """Camera origin and the three world-space axes of an upright image."""
    r_robot = rot_y(yaw)
    origin = np.array([world.START_X, 0.0, world.START_Z])  # replaced by caller
    r_cam = r_robot @ rot_z(-pitch) @ rot_x(roll)
    forward = r_cam[:, 0]
    right = -r_cam[:, 1]
    up = r_cam[:, 2]
    return r_robot, forward, right, up


def pose_at(course: Course, s: float, lateral: float, yaw_error: float):
    """A pose ``s`` metres along the course, offset right and yawed in radians."""
    i = int(np.clip(np.searchsorted(course.cum, s, side="right") - 1,
                    0, len(course.seg_len) - 1))
    t = float(np.clip((s - course.cum[i]) / course.seg_len[i], 0.0, 1.0))
    p = course.points[i] + t * course.seg_dir[i] * course.seg_len[i]
    d = course.seg_dir[i]
    right = np.array([-d[1], d[0]])
    x, z = p + lateral * right
    yaw = math.atan2(-d[1], d[0]) + yaw_error
    return float(x), float(z), float(yaw)


def segment_distance(px: np.ndarray, pz: np.ndarray):
    """Signed across-track distance and along-track distance to the nearest road."""
    best = np.full(px.shape, np.inf)
    along_best = np.zeros(px.shape)
    for cx, cz, yaw, length in world.SEGMENTS:
        ux, uz = math.cos(yaw), -math.sin(yaw)
        dx, dz = px - cx, pz - cz
        along = dx * ux + dz * uz
        across = dz * ux - dx * uz          # right = (sin yaw, cos yaw) = (-uz, ux)
        inside = np.abs(along) <= length / 2.0
        candidate = np.where(inside, np.abs(across), np.inf)
        closer = candidate < best
        best = np.where(closer, candidate, best)
        along_best = np.where(closer, across, along_best)
    return best, along_best


def ray_box(origin, direction, centre, half):
    """First positive ray/box hit distance, or infinity."""
    lo, hi = centre - half, centre + half
    t0 = np.zeros(direction.shape[:-1])
    t1 = np.full(t0.shape, np.inf)
    valid = np.ones(t0.shape, dtype=bool)
    for axis in range(3):
        d = direction[..., axis]
        ok = np.abs(d) > 1e-9
        a = (lo[axis] - origin[axis]) / np.where(ok, d, 1.0)
        b = (hi[axis] - origin[axis]) / np.where(ok, d, 1.0)
        near, far = np.minimum(a, b), np.maximum(a, b)
        t0 = np.where(ok, np.maximum(t0, near), t0)
        t1 = np.where(ok, np.minimum(t1, far), t1)
        valid &= (~ok) | ((np.maximum(lo[axis], hi[axis]) - origin[axis]) / np.where(ok, d, 1.0) >= 0)
    hit = np.where(valid & (t0 <= t1) & (t1 > 0), np.maximum(t0, 0.0), np.inf)
    return hit


def render_scene(course: Course, s: float, lateral: float, yaw_error: float,
                 pitch_error: float = 0.0, height_error: float = 0.0,
                 jitter: float = P.VERIFY["noise"], rng=None) -> tuple[np.ndarray, np.ndarray]:
    """Return a BGR uint8 image and a uint8 class mask for one camera pose."""
    rng = rng or np.random.default_rng(0)
    x, z, yaw = pose_at(course, s, lateral, yaw_error)
    r_robot, forward, right, up = camera_frame(yaw, PITCH + pitch_error)
    origin = np.array([x, 0.0, z]) + r_robot @ MOUNT
    origin[1] += height_error

    u, v = np.meshgrid(np.arange(WIDTH) + 0.5, np.arange(HEIGHT) + 0.5)
    rays = (forward[None, None, :] * FOCAL
            + right[None, None, :] * (u - CX)[..., None]
            + up[None, None, :] * (CY - v)[..., None])
    ground_y = world.ROAD_TOP
    hits_ground = rays[..., 1] < -1e-6
    t = np.where(hits_ground, (ground_y - origin[1]) / np.where(hits_ground, rays[..., 1], -1.0), -1.0)
    px = origin[0] + rays[..., 0] * t
    pz = origin[2] + rays[..., 2] * t
    on_floor = hits_ground & (t > 0) & (np.abs(px) <= world.ARENA_X / 2) & (np.abs(pz) <= world.ARENA_Z / 2)

    across, along = segment_distance(px, pz)
    on_road = on_floor & (across <= world.ROAD_WIDTH / 2.0)
    on_line = on_road & (np.abs(along) <= world.LINE_WIDTH / 2.0)

    # Start checker strip: two-tone but never as dark as the centreline, so the
    # line class stays unambiguous.
    ux, uz = math.cos(world.START_YAW), -math.sin(world.START_YAW)
    dx, dz = px - world.START_X, pz - world.START_Z
    chk_along = dx * ux + dz * uz
    chk_across = dz * ux - dx * uz
    checker = (on_road & (np.abs(chk_along) < P.DATASET["checker_half_m"])
               & (np.abs(chk_across) < world.ROAD_WIDTH / 2))
    dark_square = checker & ((np.floor((chk_across + world.ROAD_WIDTH / 2)
                                      / (world.ROAD_WIDTH / 8)).astype(int) % 2) == 0)

    # Background must have its own id: reusing LINE (0) here would label the
    # whole sky as centreline. YOLO has no polygon for class 3.
    mask = np.full((HEIGHT, WIDTH), BACKGROUND, dtype=np.uint8)
    mask[on_road] = ROAD
    mask[on_line] = LINE
    color = np.zeros((HEIGHT, WIDTH, 3), dtype=np.float32)
    color[...] = SKY
    color[on_floor] = FLOOR
    color[on_road] = COLOURS[ROAD]
    color[on_line] = COLOURS[LINE]
    color[dark_square] = P.DATASET["color_dark_check"]

    # Obstacles are 3-D boxes: a hit can occur in front of the ground plane.
    for index, (ox, oz, size, base, name) in enumerate(world.OBSTACLES):
        centre = np.array([ox, size / 2.0 + world.ROAD_TOP, oz])
        rel = centre - origin
        depth = float(rel @ forward)
        if depth < 0 or abs(float(rel @ right)) > depth * math.tan(FOV / 2) * 1.5:
            continue                      # outside the horizontal field of view
        half = np.full(3, size / 2.0)
        th = ray_box(origin, rays, centre, half)
        visible = th < t
        mask[visible] = OBSTACLE
        tint = np.array(COLOURS[OBSTACLE] if index == 0 else ORANGE, dtype=np.float32)
        color[visible] = tint

    # Photometric jitter: applied after the masks, so labels remain exact.
    falloff = (1.0 - P.DATASET["falloff"]
               * np.clip(t / P.DATASET["falloff_range_m"], 0.0, 1.0))
    color *= falloff[..., None]
    color += rng.normal(0.0, jitter, color.shape).astype(np.float32)
    color = np.clip(color, 0.0, 1.0)
    gamma = rng.uniform(P.DATASET["gamma_min"], P.DATASET["gamma_max"])
    if gamma != 1.0:
        color = np.clip(color ** gamma, 0.0, 1.0)
    image = (color * 255.0).astype(np.uint8)
    if rng.random() < P.DATASET["blur_probability"]:
        image = cv2.GaussianBlur(image, (3, 3), 0.6)
    return image, mask


def mask_polygons(mask: np.ndarray, class_id: int) -> list[list[float]]:
    """YOLO-seg polygons in normalised image coordinates."""
    binary = (mask == class_id).astype(np.uint8) * 255
    contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for contour in contours:
        if cv2.contourArea(contour) < P.DATASET["contour_min_area"]:
            continue
        approx = cv2.approxPolyDP(contour, P.DATASET["poly_epsilon"], True).reshape(-1, 2)
        if len(approx) < 3:
            rect = cv2.minAreaRect(contour)
            approx = cv2.boxPoints(rect).astype(int)
        points = approx.astype(float)
        points[:, 0] /= WIDTH
        points[:, 1] /= HEIGHT
        out.append([round(float(v), 5) for pair in points for v in pair])
    return out


def generate(count: int, split: str, course: Course, seed: int) -> None:
    images = DATA / "images" / split
    labels = DATA / "labels" / split
    images.mkdir(parents=True, exist_ok=True)
    labels.mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(seed)
    for index in range(count):
        s = float(rng.uniform(0.0, course.length))
        # بخشی از قابها عمداً بدون خط هستند تا مدل «نبود خط» را هم یاد بگیرد.
        lateral = float(rng.uniform(-P.DATASET["lateral_far_m"], P.DATASET["lateral_far_m"])
                        if rng.random() < P.DATASET["far_probability"]
                        else rng.uniform(-P.DATASET["lateral_m"], P.DATASET["lateral_m"]))
        yaw_error = float(rng.uniform(-math.radians(P.DATASET["yaw_jitter_deg"]),
                                      math.radians(P.DATASET["yaw_jitter_deg"])))
        pitch_error = float(rng.uniform(-math.radians(P.DATASET["pitch_jitter_deg"]),
                                        math.radians(P.DATASET["pitch_jitter_deg"])))
        height_error = float(rng.uniform(-P.DATASET["height_jitter_m"],
                                         P.DATASET["height_jitter_m"]))
        frame, mask = render_scene(course, s, lateral, yaw_error, pitch_error,
                                   height_error, rng=rng)
        lines = []
        for class_id in (LINE, ROAD, OBSTACLE):
            for polygon in mask_polygons(mask, class_id):
                lines.append(" ".join([str(class_id)] + [f"{v:.5f}" for v in polygon]))
        stem = f"{split}_{index:05d}"
        full = cv2.resize(frame, (OUTPUT_WIDTH, OUTPUT_HEIGHT), interpolation=cv2.INTER_LINEAR)
        cv2.imwrite(str(images / f"{stem}.jpg"), full,
                    [cv2.IMWRITE_JPEG_QUALITY, P.DATASET["jpeg_quality"]])
        (labels / f"{stem}.txt").write_text("\n".join(lines), encoding="utf-8")
    print(f"{split}: {count} images in {images}")


def write_data_yaml() -> None:
    text = (
        "path: datasets/line_synth\n"
        "train: images/train\n"
        "val: images/val\n"
        f"nc: {len(COLOURS)}\n"
        "names: [line, road, obstacle]\n"
    )
    (DATA / "data.yaml").write_text(text, encoding="utf-8")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--train", type=int, default=P.DATASET["train"])
    parser.add_argument("--val", type=int, default=P.DATASET["val"])
    parser.add_argument("--seed", type=int, default=P.DATASET["seed"])
    args = parser.parse_args()
    if not PATH_JSON.is_file():
        raise SystemExit(f"missing {PATH_JSON}; run tools/build_world.py first")
    course = Course.from_json(PATH_JSON)
    generate(args.train, "train", course, args.seed)
    generate(args.val, "val", course, args.seed + 1)
    write_data_yaml()
    print(f"course {course.length:.2f} m; dataset in {DATA}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
