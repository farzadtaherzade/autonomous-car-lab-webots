#!/usr/bin/env python3
"""Webots line follower: the camera sees the line, the path model steers the car.

Run it from Webots (controller field "line_follower"), or headless:

    PATH="$PWD/.venv/Scripts:$PATH" \
      "/c/Program Files/Webots/msys64/ucrt64/bin/webots.exe" \
      --mode=fast --batch --stdout --stderr worlds/test_track.wbt

Webots runs the controller with the ``python`` it finds on PATH, so putting the
project venv first is what makes numpy (and optional OpenCV) available.

Optional arguments (Webots appends them from the controller's ``args`` field,
or pass them yourself for a headless experiment):

    --max-steps N     stop and write the summary after N control steps
    --debug-frames    write annotated PNGs every N steps
    --no-reset        keep driving past the end of the pavement
    --tag NAME        suffix for the log directory
    --capture-frame P write the first camera frame to a PPM file
    --capture-only    stop right after that frame is written
    --detector NAME   classical (default) or yolo
    --model PATH      YOLO segmentation weights (default: models/line_yolov8n_seg.pt)
    --capture-poses D capture seeded camera poses for the live-model gate

Webots passes no arguments unless the robot declares ``controllerArgs``, so
headless experiments use the environment instead:

    LINE_FOLLOWER_ARGS="--max-steps 4000" webotsw.exe --batch worlds/test_track.wbt
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import shlex
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import calibration                     # noqa: E402
import camera_enhance as enhance_lib   # noqa: E402
import control as control_lib          # noqa: E402
import logger as logger_lib            # noqa: E402
import params as P                     # noqa: E402
import perception as perception_lib    # noqa: E402
import report as report_lib            # noqa: E402
from track import Course               # noqa: E402

PROJECT = HERE.parents[1]
# تمام مسیرها و آستانهها از .env خوانده میشوند؛ مقادیر پیشفرض همان مقادیر قبلیاند.


def parse_args(argv):
    # Webots launches controllers without command-line arguments unless the
    # robot sets `controllerArgs`, so LINE_FOLLOWER_ARGS is the hook used for
    # headless experiments (see the module docstring).
    extra = shlex.split(os.environ.get("LINE_FOLLOWER_ARGS", ""))
    parser = argparse.ArgumentParser(add_help=True)
    parser.add_argument("--max-steps", type=int, default=P.SIM["max_steps_default"])
    parser.add_argument("--debug-frames", action="store_true")
    parser.add_argument("--no-reset", action="store_true")
    parser.add_argument("--tag", type=str, default="")
    parser.add_argument("--path-json", type=str, default=str(P.PATHS["path_json"]))
    parser.add_argument("--capture-frame", type=str, default="",
                        help="write the first camera frame to this PPM path")
    parser.add_argument("--capture-only", action="store_true",
                        help="stop after writing the captured frame")
    parser.add_argument("--capture-at-step", type=int, default=P.SIM["capture_at_step"],
                        help="let the renderer settle for N steps before capturing")
    parser.add_argument("--detector", type=str, choices=("classical", "yolo"),
                        default=P.SIM["detector_default"], help="line detection backend")
    parser.add_argument("--model", type=str, default=str(P.PATHS["weights"]),
                        help="YOLO segmentation weights")
    parser.add_argument("--capture-poses", type=str, default="",
                        help="capture seeded poses into this directory and stop")
    parser.add_argument("--viewer", action="store_true",
                        help="show the live camera/tracking window (off by default)")
    args, _unknown = parser.parse_known_args(extra + list(argv[1:]))
    return args


def decode_image(raw) -> np.ndarray:
    """Drop the alpha byte and keep the three colour channels.

    Webots has shipped both BGRA and RGBA buffers depending on the release, and
    the pipeline only ever uses luminance (R/G/B weights 0.299/0.587/0.114), so
    a channel swap changes a coloured object's brightness by a few percent and
    nothing else. Not guessing the order removes a whole class of calibration
    bug without costing any accuracy on the grey road / black line.
    """
    frame = np.frombuffer(raw, dtype=np.uint8).reshape(
        P.CAMERA["height"], P.CAMERA["width"], 4)
    return frame[:, :, :3].copy()


def write_ppm(path: Path, frame_rgb: np.ndarray) -> None:
    """Minimal P6 writer so frame capture needs no image library."""
    height, width = frame_rgb.shape[:2]
    data = np.clip(frame_rgb, 0, 255).astype(np.uint8).tobytes()
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(f"P6\n{width} {height}\n255\n".encode("ascii") + data)


def source_hash() -> str:
    digest = hashlib.sha256()
    for name in ("line_follower.py", "perception.py", "control.py", "track.py",
                 "params.py", "logger.py", "report.py", "calibration.py",
                 "yolo_perception.py", "viewer.py", "hud.py", "camera_enhance.py"):
        path = HERE / name
        if path.is_file():
            digest.update(path.read_bytes())
    root_config = HERE.parents[1] / "config.py"
    if root_config.is_file():
        digest.update(root_config.read_bytes())
    return digest.hexdigest()[:16]


def check_calibration(course_json: dict) -> list[str]:
    """Warn when the controller's camera copy disagrees with the built world."""
    problems = []
    cam = course_json.get("camera", {})
    if cam:
        if abs(float(cam.get("mount_height_m", 0.0)) - P.CAMERA["mount_height_m"]) > P.SIM["cal_tolerance"]:
            problems.append(f"camera mount {cam.get('mount_height_m')} != {P.CAMERA['mount_height_m']}")
        if abs(float(cam.get("pitch_deg", 0.0)) - P.CAMERA["pitch_deg"]) > P.SIM["cal_tolerance"]:
            problems.append(f"camera pitch {cam.get('pitch_deg')} != {P.CAMERA['pitch_deg']}")
        if abs(float(cam.get("hfov_deg", 0.0)) - P.CAMERA["hfov_deg"]) > P.SIM["cal_tolerance"]:
            problems.append(f"camera hfov {cam.get('hfov_deg')} != {P.CAMERA['hfov_deg']}")
        if int(cam.get("width", 0)) != P.CAMERA["width"] or int(cam.get("height", 0)) != P.CAMERA["height"]:
            problems.append("camera resolution differs from the built world")
    veh = course_json.get("vehicle", {})
    if veh and abs(float(veh.get("track_width_m", 0.0)) - P.VEHICLE["track_width_m"]) > P.SIM["cal_tolerance"]:
        problems.append(f"track width {veh.get('track_width_m')} != {P.VEHICLE['track_width_m']}")
    return problems


def pose_yaw(orientation) -> float:
    """Heading of the robot's local +X in the world's x/z plane."""
    return float(np.arctan2(-orientation[6], orientation[0]))


def start_pose_error(position, orientation, start_xyz, start_yaw) -> dict:
    """Compare the loaded robot pose with the authored start pose."""
    dx = float(position[0]) - float(start_xyz[0])
    dy = float(position[1]) - float(start_xyz[1])
    dz = float(position[2]) - float(start_xyz[2])
    yaw = pose_yaw(orientation)
    dyaw = math.degrees(math.atan2(math.sin(yaw - start_yaw),
                                   math.cos(yaw - start_yaw)))
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(orientation[4])))))
    return {
        "position_m": math.hypot(dx, dz),
        "height_m": abs(dy),
        "yaw_deg": abs(dyaw),
        "tilt_deg": tilt,
        "loaded_xyz": [round(float(v), 4) for v in position],
        "loaded_yaw_deg": round(math.degrees(yaw), 2),
        "expected_xyz": [round(float(v), 4) for v in start_xyz],
        "expected_yaw_deg": round(math.degrees(start_yaw), 2),
    }


def teleport_to_start(self_node, translation_field, rotation_field,
                      start_xyz, start_yaw, reset_wheels: bool = False) -> None:
    """Put the robot back on the authored start pose and stop it."""
    translation_field.setSFVec3f([float(start_xyz[0]), float(start_xyz[1]),
                                  float(start_xyz[2])])
    rotation_field.setSFRotation([0.0, 1.0, 0.0, float(start_yaw)])
    for name in ("linearVelocity", "angularVelocity"):
        try:
            field = self_node.getField(name)
            if field is not None:
                field.setSFVec3f([0.0, 0.0, 0.0])
        except Exception:
            pass
    if not reset_wheels:
        return
    children = self_node.getField("children")
    if children is None:
        return
    for index in range(children.getCount()):
        child = children.getMFNode(index)
        if child is None or child.getTypeName() != "HingeJoint":
            continue
        params_field = child.getField("jointParameters")
        params = params_field.getSFNode() if params_field is not None else None
        position = params.getField("position") if params is not None else None
        if position is not None:
            try:
                position.setSFFloat(0.0)
            except Exception:
                pass


def hud_lines(program: dict, camera_meta: dict, fit: dict | None,
              progress_m: float, status: str,
              detection: dict | None = None,
              enhance_stats: dict | None = None,
              timing: dict | None = None,
              command: dict | None = None, tuning: dict | None = None) -> list[str]:
    """Compact program/tracking lines for the supervisor HUD."""
    mount = camera_meta.get("mount", (0.0, 0.0, 0.0))
    if fit is None:
        tracking = "conf -- · err -- · progress --"
    else:
        tracking = (f"conf {fit['confidence']:.3f} · err {fit['c'] * 1000:+.1f} mm · "
                    f"progress {progress_m:.2f} m")
    if detection:
        tracking += (f" · det {detection.get('det_conf', 0.0):.3f} · "
                     f"mask {detection.get('mask_px', 0)} px · "
                     f"infer {detection.get('infer_ms', 0.0):.1f} ms")
    if enhance_stats:
        tracking += (f" · enh {enhance_stats.get('enhance_ms', 0.0):.1f} ms · "
                     f"clahe d {enhance_stats.get('clahe_delta', 0.0):.1f} · "
                     f"sharp {enhance_stats.get('sharpness', 0.0):.2f}")
    if timing:
        tracking += (f" · vision {timing.get('vision_ms', 0.0):.1f} ms · "
                     f"frame {timing.get('frame_ms', 0.0):.1f} ms")
    motion = "Waiting for camera and control data"
    if command is not None:
        motion = (f"target {command['speed_mps']:.2f} m/s · yaw {command['omega']:+.2f} rad/s · "
                  f"wheels L {command['left_motor_rad_s']:+.1f} / "
                  f"R {command['right_motor_rad_s']:+.1f} rad/s")
    lines = [
        "Autonomous Car Vision Lab",
        f"project: {program['project']}",
        f"world: {program['world']}",
        f"Python · {program['algorithm']} · {program['detector_runtime']}",
        f"image: {program['image_processing']}",
        f"camera: mount {mount[0]:+.3f} {mount[1]:+.3f} {mount[2]:+.3f} · "
        f"p/r/y {camera_meta.get('pitch_deg', 0):.1f}/"
        f"{camera_meta.get('roll_deg', 0):.1f}/{camera_meta.get('yaw_deg', 0):.1f}°",
        tracking,
        motion,
        f"status: {status}",
    ]
    if tuning is not None:
        lines += [
            f"Tuning: speed cap {tuning['speed_max_mps']:.2f} m/s · "
            f"look-ahead limit {tuning['lookahead_max_m']:.2f} m",
            "Focus Webots 3D view · U/J speed · I/K look-ahead · R reset · T save report",
        ]
    return lines


def annotated_frame(result, command: dict) -> np.ndarray:
    """BEV | posterior | fit overlay, side by side, for the debug PNGs."""
    import cv2

    bev = np.clip(result["bev_rgb"] * 255.0, 0, 255).astype(np.uint8)
    heat = (np.clip(result["posterior"], 0, 1) * 255).astype(np.uint8)
    heat = cv2.applyColorMap(heat, cv2.COLORMAP_INFERNO)
    overlay = cv2.resize(bev, (bev.shape[1] * 3, bev.shape[0] * 3), interpolation=cv2.INTER_NEAREST)
    fit = result["fit"]
    bev_obj = P.BIRDSEYE
    scale = 3.0
    for row in range(overlay.shape[0]):
        d = bev_obj["forward_min_m"] + (row / scale + 0.5) * bev_obj["resolution_m"]
        x_lat = fit["a"] * d * d + fit["b"] * d + fit["c"]
        col = int((x_lat + bev_obj["lateral_half_m"]) / bev_obj["resolution_m"] * scale)
        if 0 <= col < overlay.shape[1]:
            cv2.circle(overlay, (col, row), 1, (0, 255, 0), -1)
    heat = cv2.resize(heat, (overlay.shape[1], overlay.shape[0]), interpolation=cv2.INTER_NEAREST)
    canvas = np.hstack([overlay, heat])
    text = (f"conf {fit['confidence']:.2f}  a {fit['a']:+.2f}  c {fit['c'] * 1000:+.0f}mm  "
            f"v {command['speed_mps']:.2f}  w {command['omega']:+.2f}")
    cv2.putText(canvas, text, (6, 16), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
    return canvas


def capture_poses(robot, camera, course, directory: Path, translation_field,
                  rotation_field):
    """Save camera views at seeded poses for the live-model transfer gate."""
    import cv2

    directory.mkdir(parents=True, exist_ok=True)
    # آستانهها و تعداد قابها از .env میآیند تا آزمایشها قابلتکرار باشند.
    rng = np.random.default_rng(P.SIM["capture_seed"])
    count = int(P.YOLO["capture_poses"])
    log_path = directory / "captures.jsonl"
    with log_path.open("w", encoding="utf-8") as handle:
        for index in range(count):
            s = float(rng.uniform(0.0, course.length))
            i = int(np.clip(np.searchsorted(course.cum, s, side="right") - 1,
                            0, len(course.seg_len) - 1))
            t = float(np.clip((s - course.cum[i]) / course.seg_len[i], 0.0, 1.0))
            p = course.points[i] + t * course.seg_dir[i] * course.seg_len[i]
            lateral = float(rng.uniform(-P.SIM["capture_lateral_m"],
                                        P.SIM["capture_lateral_m"]))
            right = np.array([-course.seg_dir[i, 1], course.seg_dir[i, 0]])
            x, z = p + lateral * right
            d = course.seg_dir[i]
            # Keep the heading close to the course: the gate compares the
            # fitted lateral offset with the known robot offset, which is only
            # equivalent when the camera is nearly aligned with the road.
            yaw = float(math.atan2(-d[1], d[0])
                        + rng.uniform(-math.radians(P.SIM["capture_yaw_deg"]),
                                      math.radians(P.SIM["capture_yaw_deg"])))
            translation_field.setSFVec3f([float(x), P.SIM["start_height_m"], float(z)])
            rotation_field.setSFRotation([0.0, 1.0, 0.0, yaw])
            # چند گام صبر میکنیم تا رندرر Webots با مکان جدید هماهنگ شود.
            for _ in range(P.SIM["capture_settle_steps"]):
                robot.step(int(robot.getBasicTimeStep()))
            raw = camera.getImage()
            if raw is None:
                continue
            frame = decode_image(raw)          # BGR bytes, exactly as Webots sends them
            stem = f"pose_{index:03d}"
            cv2.imwrite(str(directory / f"{stem}.png"), frame)
            truth = course.project(float(x), float(z))
            actual = robot.getSelf().getPosition()
            handle.write(json.dumps({
                "image": f"{stem}.png", "x": float(x), "z": float(z), "yaw": yaw,
                "actual_x": float(actual[0]), "actual_z": float(actual[2]),
                "s": truth["s"], "lateral": truth["lateral"],
            }) + "\n")
    print(f"[line_follower] captured {count} poses in {directory}")


def main(argv):
    args = parse_args(argv)
    path_json = Path(args.path_json)
    if not path_json.is_absolute() and not path_json.is_file():
        path_json = PROJECT / path_json

    from controller import Supervisor           # only importable inside Webots

    robot = Supervisor()
    timestep = int(robot.getBasicTimeStep())
    dt = timestep / 1000.0

    camera = robot.getDevice("front_camera")
    camera.enable(timestep)
    left = robot.getDevice("left_motor")
    right = robot.getDevice("right_motor")
    for motor in (left, right):
        motor.setPosition(float("inf"))
        motor.setVelocity(0.0)

    course_json = json.loads(path_json.read_text(encoding="utf-8"))
    course = Course.from_json(path_json)
    arena = course_json.get("arena_size_m")
    limit_x, limit_z = ((arena[0] / 2 + 0.2, arena[1] / 2 + 0.2) if arena else
                        (P.SIM["arena_limit_x"], P.SIM["arena_limit_z"]))
    control_settings = dict(P.CONTROL)
    loop = course_json.get("loop", False)
    checkpoint = 1
    speed_file = os.getenv("LAB_SPEED")
    stop_file = os.getenv("LAB_STOP")
    if loop:
        control_settings["wheel_speed_limit_mps"] = 0.90
    keyboard = robot.getKeyboard() if course_json.get("live_tuning", False) and not os.getenv("LAB_SCORED") else None
    held_keys: set[int] = set()
    tuning_events = []
    if keyboard is not None:
        keyboard.enable(timestep)
        print("[tuning] Focus the Webots 3D view. U/J speed, I/K look-ahead, R reset, T save report.")
    calibration_issues = check_calibration(course_json)
    if calibration_issues:
        print(f"[line_follower] CALIBRATION MISMATCH: {calibration_issues}", file=sys.stderr)

    start = course_json.get("start", {})
    start_xyz = [float(start.get("x", 0.0)), P.SIM["start_height_m"],
                 float(start.get("z", 0.0))]
    start_yaw = float(start.get("yaw", 0.0))

    self_node = robot.getSelf()
    translation_field = self_node.getField("translation")
    rotation_field = self_node.getField("rotation")

    guard = start_pose_error(self_node.getPosition(), self_node.getOrientation(),
                             start_xyz, start_yaw)
    guard["action"] = "ok"
    if (guard["position_m"] > P.SIM["start_tol_m"]
            or guard["height_m"] > P.SIM["start_y_tol_m"]
            or guard["yaw_deg"] > P.SIM["start_tol_deg"]
            or guard["tilt_deg"] > P.SIM["start_tilt_deg"]):
        guard["action"] = "reset"
        print("=" * 72)
        print("[line_follower] START POSE MISMATCH - the world was probably saved mid-run")
        print(f"[line_follower] loaded   xyz {guard['loaded_xyz']} yaw {guard['loaded_yaw_deg']} deg")
        print(f"[line_follower] expected xyz {guard['expected_xyz']} yaw {guard['expected_yaw_deg']} deg")
        print(f"[line_follower] deltas   pos {guard['position_m'] * 1000:.0f} mm · "
              f"height {guard['height_m'] * 1000:.0f} mm · yaw {guard['yaw_deg']:.1f} deg · "
              f"tilt {guard['tilt_deg']:.1f} deg")
        print("[line_follower] resetting robot to the authored start pose")
        print("=" * 72, file=sys.stderr)
        teleport_to_start(self_node, translation_field, rotation_field,
                          start_xyz, start_yaw, reset_wheels=True)
        robot.step(timestep)

    camera_node = None
    device_children = self_node.getField("children")
    for index in range(device_children.getCount()):
        child = device_children.getMFNode(index)
        if child is not None and child.getTypeName() == "Camera":
            camera_node = child
            break
    if camera_node is None:
        raise SystemExit("front_camera node not found in the robot's children")

    cam = calibration.measure(self_node, camera_node)
    print(f"[line_follower] camera calibration: {calibration.describe(cam)}")
    bev = perception_lib.Birdseye(
        P.CAMERA, P.BIRDSEYE,
        rot=cam["rot"], mount=cam["mount"], height=cam["height"],
        focal=(P.CAMERA["width"] / 2.0) / math.tan(camera.getFov() / 2.0),
    )
    prior = bev.row_prior(P.SEGMENTATION["far_row_prior"])
    print(f"[line_follower] bird's-eye coverage: "
          f"{bev.valid.mean() * 100:.1f}% of the grid is inside the image")

    # مقادیر دوربین یکبار محاسبه میشوند؛ پنجره زنده اختیاری است و پیشفرض خاموش است.
    camera_meta = calibration.display_meta(cam)
    viewer = None
    if args.viewer or P.VIEW["enabled"]:
        try:
            import viewer as viewer_lib              # noqa: E402
            viewer = viewer_lib.LiveViewer(bev, P.VIEW)
            print("[viewer] 1 grid · 2 path · 3 dot · q/ESC ends run · s saves a PNG")
        except Exception as exc:
            print(f"[line_follower] viewer unavailable: {exc!r}", file=sys.stderr)

    try:
        import psutil
        process = psutil.Process()
        memory_baseline = round(process.memory_info().rss / 1e6, 2)
    except ImportError:
        process, memory_baseline = None, None

    # مدل فقط یکبار بارگذاری میشود؛ گرمکردن CUDA بیرون حلقه controle قرار میگیرد
    # تا زمان آن در تأخیر اولین فریم حساب نشود.
    detector = None
    detector_info = {}
    if args.detector == "yolo":
        import yolo_perception as yolo_lib          # noqa: E402
        detector = yolo_lib.YoloLineDetector(Path(args.model), P.YOLO)
        # A black frame is enough to initialise CUDA kernels; doing it here
        # keeps the model load and first inference out of the loop's timing.
        detector_info = detector.warm_up(
            np.zeros((P.CAMERA["height"], P.CAMERA["width"], 3), dtype=np.uint8))
        print(f"[yolo] device {detector.device} · weights {detector.hash} · "
              f"warm-up {detector_info['warm_up_ms']} ms")
        if process is not None:
            detector_info["memory_after_model_mb"] = round(
                process.memory_info().rss / 1e6, 2)

    source = source_hash()
    algorithm = "YOLO segmentation" if detector is not None else "Classical EM"
    detector_runtime = "Ultralytics/PyTorch" if detector is not None else "NumPy"
    image_processing = "disabled"
    if P.ENHANCE["enabled"]:
        image_processing = "NumPy CLAHE"
        if all(P.ENHANCE[key] > 0 for key in ("unsharp_amount", "unsharp_sigma", "unsharp_radius")):
            image_processing += " + OpenCV Unsharp"
    try:
        world_path = robot.getWorldPath()
    except Exception:
        world_path = str(P.PATHS["world"])
    world_name = Path(world_path).name
    program = {
        "project": PROJECT.name,
        "world": world_name,
        "world_path": world_path,
        "controller": "line_follower",
        "detector": args.detector,
        "algorithm": algorithm,
        "detector_runtime": detector_runtime,
        "image_processing": image_processing,
        "source": source,
        "guard": guard,
        "status": "START POSE RESET" if guard["action"] == "reset" else "driving",
    }

    hud = None
    if P.HUD["enabled"] and hasattr(robot, "setLabel"):
        try:
            import hud as hud_lib                    # noqa: E402
            hud = hud_lib.SupervisorHud(robot, P.HUD)
            print("[hud] Webots supervisor HUD enabled (GUI only)")
        except Exception as exc:
            print(f"[line_follower] HUD unavailable: {exc!r}", file=sys.stderr)

    print("=" * 72)
    print(f"[program] project    : {PROJECT}")
    print(f"[program] world      : {world_path}")
    print(f"[program] controller : Python · {algorithm} · {detector_runtime}")
    print(f"[program] image      : {image_processing}")
    print(f"[program] source     : {source}")
    print(f"[program] camera     : mount {camera_meta['mount']} · "
          f"pitch {camera_meta['pitch_deg']:.1f}° · roll {camera_meta['roll_deg']:.1f}° · "
          f"yaw {camera_meta['yaw_deg']:.1f}°")
    print(f"[program] start      : xyz {start_xyz} · yaw {math.degrees(start_yaw):.1f}°")
    print(f"[program] start guard: {guard['action']} · pos {guard['position_m'] * 1000:.0f} mm · "
          f"yaw {guard['yaw_deg']:.1f}° · tilt {guard['tilt_deg']:.1f}°")
    normalised = world_path.replace("\\", "/")
    if "autonomous-car-lab/" in normalised and "autonomous-car-lab-webots/" not in normalised:
        print("[program] WARNING: this looks like the old autonomous-car-lab copy, not "
              "autonomous-car-lab-webots", file=sys.stderr)
    print("=" * 72)

    if P.REPORT["tracemalloc"]:
        import tracemalloc
        tracemalloc.start()

    log = logger_lib.RunLogger(
        root=P.PATHS["log_root"],
        params={"camera": P.CAMERA, "vehicle": P.VEHICLE, "birdseye": P.BIRDSEYE,
                "segmentation": P.SEGMENTATION, "fit": P.FIT, "control": P.CONTROL,
                "yolo": P.YOLO, "report": P.REPORT,
                "enhance": P.ENHANCE},
        meta={
            "controller": "line_follower",
            "implementation": "Python",
            "algorithm": algorithm,
            "detector_runtime": detector_runtime,
            "image_processing": image_processing,
            "world": world_path,
            "world_name": world_name,
            "source_hash": source,
            "startup_guard": guard,
            "detector": args.detector,
            "detector_info": detector_info,
            "model": detector_info.get("weights"),
            "model_hash": detector_info.get("model_hash"),
            "device": detector_info.get("device"),
            "warm_up_ms": detector_info.get("warm_up_ms"),
            "memory_baseline_mb": memory_baseline,
            "memory_after_model_mb": detector_info.get("memory_after_model_mb"),
            "timestep_ms": timestep,
            "devices": [camera.getName(), left.getName(), right.getName()],
            "course_length_m": course.length,
            "course_points": len(course.points),
            "calibration_issues": calibration_issues,
            "camera_measured": {
                "mount_m": [round(float(v), 4) for v in cam["mount"]],
                "pitch_deg": round(cam["pitch_deg"], 2),
                "reading": cam["reading"],
                "offset_error_mm": round(cam["mount_error_m"] * 1000, 2),
                "bev_coverage": round(float(bev.valid.mean()), 3),
            },
            "args": vars(args),
        },
        tag=args.tag or Path(args.path_json).stem,
        debug_frames=args.debug_frames,
        flush_every=P.LOGGING["flush_every"],
    )
    print(f"[line_follower] logging to {log.dir}")

    integral = 0.0
    passes = 0
    excursions = 0
    progress_total = 0.0
    last_x, last_z = start_xyz[0], start_xyz[2]
    last_t = float(robot.getTime())
    captured = False
    step = 0
    started = time.perf_counter()
    cpu_origin = time.process_time()
    sampled_at = started
    cpu_percent = None
    if process:
        process.cpu_percent()  # Prime the nonblocking interval counter.
    frame_started = started
    stop_reason = "max-steps"

    if hud is not None:
        hud.show(hud_lines(program, camera_meta, None, 0.0,
                           program["status"],
                           tuning=control_settings if keyboard is not None else None),
                 warning=guard["action"] == "reset")

    try:
        while True:
            if args.capture_poses and step == 0:
                capture_poses(robot, camera, course, Path(args.capture_poses),
                              translation_field, rotation_field)
                stop_reason = "capture-poses"
                break
            stepped = robot.step(timestep)
            if stepped == -1:
                stop_reason = "simulation ended"
                break
            if args.max_steps and step >= args.max_steps:
                stop_reason = "max-steps reached"
                break
            if stop_file and (passes >= 3 or Path(stop_file).exists()):
                stop_reason = "completed" if passes >= 3 else "dashboard stopped"
                break
            if keyboard is not None:
                pressed = set()
                while (key := keyboard.getKey()) != -1:
                    pressed.add(key)
                fresh = pressed - held_keys
                held_keys = pressed
                if ord("T") in fresh:
                    stop_reason = "keyboard-finish"
                    break
                before = (control_settings["speed_max_mps"], control_settings["lookahead_max_m"])
                if speed_file and step % 5 == 0:
                    for name, setting, low, high in (
                        ("speed", "speed_max_mps", 0.14, 0.90),
                        ("lookahead", "lookahead_max_m", 0.20, 0.72),
                    ):
                        source = Path(speed_file).with_name(name)
                        if source.exists():
                            pending = source.rename(source.with_suffix(".reading"))
                            control_settings[setting] = min(high, max(low, float(pending.read_text())))
                            pending.unlink()
                control_lib.tune(control_settings, P.CONTROL, fresh, P.BIRDSEYE["forward_max_m"])
                after = (control_settings["speed_max_mps"], control_settings["lookahead_max_m"])
                if after != before:
                    tuning_events.append({"step": step, "sim_time_s": float(robot.getTime()),
                                          "speed_max_mps": round(after[0], 4),
                                          "lookahead_max_m": round(after[1], 4)})
                    print(f"[tuning] speed cap {after[0]:.2f} m/s · look-ahead limit {after[1]:.2f} m")

            raw = camera.getImage()
            if raw is None:
                step += 1
                continue

            now = time.perf_counter()
            frame_ms = (now - frame_started) * 1000.0
            frame_started = now

            if process and now - sampled_at >= 0.5:
                cpu_percent = process.cpu_percent()
                sampled_at = now
            t_vision = time.perf_counter()
            frame = decode_image(raw)
            rss_mb = round(process.memory_info().rss / 1e6, 2) if process else None
            if args.capture_frame and not captured and step >= args.capture_at_step:
                write_ppm(Path(args.capture_frame), frame)
                captured = True
                print(f"[line_follower] captured {frame.shape[1]}x{frame.shape[0]} "
                      f"frame at step {step} to {args.capture_frame}")
                children = self_node.getField("children")
                for index in range(children.getCount()):
                    child = children.getMFNode(index)
                    if child is not None and child.getTypeName() == "Camera":
                        cpos = child.getPosition()
                        cori = child.getOrientation()
                        forward = (cori[0], cori[3], cori[6])
                        print(f"[line_follower] camera world pos "
                              f"{[round(v, 3) for v in cpos]} "
                              f"forward {[round(v, 3) for v in forward]}")
                        print(f"[line_follower] camera orientation "
                              f"{[round(v, 3) for v in cori]}")
                print(f"[line_follower] robot world pos "
                      f"{[round(v, 3) for v in self_node.getPosition()]} "
                      f"orientation {[round(v, 3) for v in self_node.getOrientation()]}")
                if args.capture_only:
                    stop_reason = "capture-only"
                    break
            # Enhancement runs inside the vision timing: the enhanced frame
            # feeds both perception and the viewer, so the timing (and the
            # picture) honestly include its cost.
            raw_frame = frame
            frame, enhance_stats = enhance_lib.enhance(frame, P.ENHANCE)
            # هر دو آشکارساز خروجی یکسانی میدهند؛ کنترل و لاگر تفاوتی نمیدانند.
            if detector is None:
                result = perception_lib.perceive(frame, bev, prior,
                                                 P.SEGMENTATION, P.FIT)
                detection = {}
            else:
                result = yolo_lib.perceive_yolo(frame, detector, bev, prior, P.FIT)
                detection = result["detection"]
            vision_ms = (time.perf_counter() - t_vision) * 1000.0

            fit = result["fit"]
            cmd = control_lib.command(fit, fit["confidence"], integral, dt,
                                      control_settings, P.VEHICLE)
            integral = cmd["integral"]
            left.setVelocity(cmd["left_motor_rad_s"])
            right.setVelocity(cmd["right_motor_rad_s"])

            pose = self_node.getPosition()
            orientation = self_node.getOrientation()
            x, z = float(pose[0]), float(pose[2])
            # Columns of getOrientation are the local axes in the world, so the
            # heading is column 0 and yaw is its +X -> -Z angle.
            yaw = float(np.arctan2(-orientation[6], orientation[0]))
            truth = course.project(x, z)
            travelled = float(np.hypot(x - last_x, z - last_z))
            now_sim = float(robot.getTime())
            v_true = travelled / (now_sim - last_t) if now_sim > last_t else None
            progress_total += travelled
            last_x, last_z, last_t = x, z, now_sim

            # A pass is one traversal of the open course; at the end the
            # supervisor puts the car back on the start line and keeps counting.
            if loop:
                fraction = truth["s"] / course.length
                if checkpoint < 4 and checkpoint / 4 <= fraction < checkpoint / 4 + 0.05:
                    checkpoint += 1
                elif checkpoint == 4 and fraction < 0.05:
                    passes += 1
                    checkpoint = 1
                elif checkpoint == 1 and fraction > 0.95:
                    truth["s"] = 0.0
            progress_s = truth["s"] + passes * course.length
            finished = truth["s"] >= course.length - P.SIM["finish_margin_m"]
            strayed = abs(x) > limit_x or abs(z) > limit_z
            if not loop and (finished or strayed) and not args.no_reset:
                passes += int(finished)
                excursions += int(strayed and not finished)
                teleport_to_start(self_node, translation_field, rotation_field,
                                  start_xyz, start_yaw, reset_wheels=False)
                left.setVelocity(0.0)
                right.setVelocity(0.0)
                integral = 0.0
                last_x, last_z = start_xyz[0], start_xyz[2]
                last_t = float(robot.getTime())
                step += 1
                continue

            log.step({
                "step": step,
                "t": round(float(robot.getTime()), 4),
                "conf": round(fit["confidence"], 4),
                "n_points": fit["n_points"],
                "residual_m": round(fit["residual_m"], 5),
                "lat_err_fit_m": round(fit["c"], 5),
                "lat_err_true_m": round(truth["lateral"], 5),
                "curvature": round(cmd["curvature"], 4),
                "omega": round(cmd["omega"], 4),
                "speed": round(cmd["speed_mps"], 4),
                "v_left": round(cmd["v_left_mps"], 4),
                "v_right": round(cmd["v_right_mps"], 4),
                "vision_ms": round(vision_ms, 3),
                "frame_ms": round(frame_ms, 3),
                "progress_m": round(progress_s, 4),
                "laps": passes,
                "mu_dark": round(result["segmentation"]["mu_dark"], 4),
                "mu_light": round(result["segmentation"]["mu_light"], 4),
                "coverage": round(fit["coverage"], 4),
                "det_conf": round(detection.get("det_conf", 0.0), 4) if detector else None,
                "mask_px": detection.get("mask_px") if detector else None,
                "infer_ms": detection.get("infer_ms") if detector else None,
                "rss_mb": rss_mb,
                "cpu_percent": cpu_percent,
                "cpu_s": time.process_time() - cpu_origin,
                "lookahead_limit": control_settings["lookahead_max_m"],
                "lookahead_m": cmd["lookahead_m"],
                "cap": control_settings["speed_max_mps"],
                "v_true": round(v_true, 4) if v_true is not None else None,
                "enhance_ms": round(enhance_stats["enhance_ms"], 3),
                "clahe_delta": round(enhance_stats["clahe_delta"], 4),
                "sharpness": round(enhance_stats["sharpness"], 4),
                "x": round(x, 4),
                "z": round(z, 4),
                "yaw": round(yaw, 4),
            })

            status = "LOW CONFIDENCE" if fit["confidence"] < 0.35 else "driving"
            if step < 20 and guard["action"] == "reset":
                status = "START POSE RESET"

            if viewer is not None and viewer.show(
                    frame, result, camera_meta,
                    {"vision_ms": vision_ms, "frame_ms": frame_ms},
                    program={**program, "status": status,
                             "step": step, "progress_m": progress_s,
                             "sim_time_s": now_sim, "passes": passes,
                             "measured_speed_mps": v_true},
                    command=cmd,
                    raw_frame=raw_frame, enhance_stats=enhance_stats):
                stop_reason = "viewer-quit"
                break

            if hud is not None and step % max(1, int(P.HUD["every"])) == 0:
                lines = hud_lines(program, camera_meta, fit, progress_s, status,
                                   detection if detector else None,
                                   enhance_stats,
                                   {"vision_ms": vision_ms,
                                    "frame_ms": frame_ms},
                                   command=cmd,
                                   tuning=control_settings if keyboard is not None else None)
                cpu = "--" if cpu_percent is None else f"{cpu_percent:.1f}"
                ram = "--" if rss_mb is None else f"{rss_mb:.1f}"
                if loop:
                    lines.append(f"Lap {min(3, passes+1)}/3")
                lines.insert(1, f"Python | CPU {cpu}% | RSS {ram} MB")
                hud.show(lines, warning=status != "driving")

            if P.SIM["status_every"] and step % int(P.SIM["status_every"]) == 0:
                print(f"[status] step {step} · conf {fit['confidence']:.3f} · "
                      f"err {fit['c'] * 1000:+.1f} mm · progress {progress_s:.2f} m · "
                      f"laps {passes}")

            if args.debug_frames and step % P.LOGGING["debug_frame_every"] == 0:
                try:
                    import cv2
                    canvas = annotated_frame(result, cmd)
                    cv2.imwrite(str(log.frame_dir() / f"{step:05d}.png"), canvas)
                except Exception as exc:
                    print(f"[line_follower] debug frame failed: {exc!r}", file=sys.stderr)

            step += 1
    except KeyboardInterrupt:
        stop_reason = "interrupted"
    except Exception as exc:
        stop_reason = f"exception: {type(exc).__name__}: {exc}"
        print(f"[line_follower] {stop_reason}", file=sys.stderr)
        import traceback
        traceback.print_exc()
        raise
    finally:
        for motor in (left, right):
            motor.setVelocity(0.0)
        if viewer is not None:
            viewer.close()
        if hud is not None:
            hud.clear()
        if process is not None:
            log.meta["memory_end_mb"] = round(process.memory_info().rss / 1e6, 2)
        if detector is not None:
            try:
                import torch
                log.meta["gpu_peak_mb"] = round(torch.cuda.max_memory_allocated() / 1e6, 2)
            except Exception:
                pass
        if P.REPORT["tracemalloc"]:
            import tracemalloc
            log.meta["tracemalloc_peak_mb"] = round(
                tracemalloc.get_traced_memory()[1] / 1e6, 2)
            tracemalloc.stop()
        wall_s = time.perf_counter() - started
        log.meta.update(steps=log.steps, wall_time_s=round(wall_s, 2))
        if keyboard is not None:
            log.meta["live_tuning_events"] = tuning_events
        (log.dir / "run.json").write_text(
            json.dumps(log.meta, indent=2, default=str), encoding="utf-8")
        summary, stats = log.close(extra={
            "stop reason": stop_reason,
            "passes": passes,
            "arena excursions": excursions,
            "calibration issues": calibration_issues or "none",
            "wall clock": f"{wall_s:.1f} s",
        })
        print("[line_follower] " + json.dumps(stats, indent=2))
        print(f"[line_follower] summary: {summary}")
        # گزارش حتماً بعد از بستهشدن لاگر نوشته میشود، حتی هنگام استثناء.
        try:
            report_md, report_json = report_lib.write(log.dir)
            print(f"[line_follower] report: {report_md}")
        except Exception as exc:
            print(f"[line_follower] report failed: {exc!r}", file=sys.stderr)

    if stop_file and stop_reason != "simulation ended":
        robot.simulationQuit(0)
    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
