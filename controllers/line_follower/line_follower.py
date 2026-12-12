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
import control as control_lib          # noqa: E402
import logger as logger_lib            # noqa: E402
import params as P                     # noqa: E402
import perception as perception_lib    # noqa: E402
import report as report_lib            # noqa: E402
from track import Course               # noqa: E402

PROJECT = HERE.parents[1]
# تمام مسیرها و آستانهها از .env خوانده میشوند؛ مقادیر پیشفرض همان مقادیر قبلیاند.
PATH_JSON = P.PATHS["path_json"]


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
                 "yolo_perception.py", "viewer.py"):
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
    course_json = json.loads(Path(PATH_JSON).read_text(encoding="utf-8"))
    start = course_json.get("start", {})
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
    return start


def main(argv):
    args = parse_args(argv)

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

    course_json = json.loads(Path(args.path_json).read_text(encoding="utf-8"))
    course = Course.from_json(Path(args.path_json))
    calibration_issues = check_calibration(course_json)
    if calibration_issues:
        print(f"[line_follower] CALIBRATION MISMATCH: {calibration_issues}", file=sys.stderr)

    self_node = robot.getSelf()
    translation_field = self_node.getField("translation")
    rotation_field = self_node.getField("rotation")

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
    camera_meta = {
        "mount": [float(v) for v in cam["mount"]],
        "pitch_deg": float(cam["pitch_deg"]),
        "roll_deg": math.degrees(math.atan2(cam["rot"][1, 0], cam["rot"][2, 0])),
        "yaw_deg": math.degrees(math.atan2(cam["forward"][2], cam["forward"][0])),
        "reading": cam["reading"],
        "mount_error_m": float(cam["mount_error_m"]),
    }
    viewer = None
    if args.viewer or P.VIEW["enabled"]:
        try:
            import viewer as viewer_lib              # noqa: E402
            viewer = viewer_lib.LiveViewer(
                (P.CAMERA["width"], P.CAMERA["height"]), P.VIEW)
            print("[viewer] live window enabled · q/ESC stops · s saves a PNG")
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

    if P.REPORT["tracemalloc"]:
        import tracemalloc
        tracemalloc.start()

    start = course_json.get("start", {})
    start_xyz = [float(start.get("x", 0.0)), P.SIM["start_height_m"],
                 float(start.get("z", 0.0))]
    start_yaw = float(start.get("yaw", 0.0))

    log = logger_lib.RunLogger(
        root=PROJECT / P.LOGGING["root"],
        params={"camera": P.CAMERA, "vehicle": P.VEHICLE, "birdseye": P.BIRDSEYE,
                "segmentation": P.SEGMENTATION, "fit": P.FIT, "control": P.CONTROL,
                "yolo": P.YOLO, "report": P.REPORT},
        meta={
            "controller": "line_follower",
            "world": "worlds/test_track.wbt",
            "source_hash": source_hash(),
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
    last_t = 0.0
    captured = False
    step = 0
    started = time.perf_counter()
    frame_started = started
    stop_reason = "max-steps"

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

            raw = camera.getImage()
            if raw is None:
                step += 1
                continue

            now = time.perf_counter()
            frame_ms = (now - frame_started) * 1000.0
            frame_started = now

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
                                      P.CONTROL, P.VEHICLE)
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
            progress_s = truth["s"] + passes * course.length
            finished = truth["s"] >= course.length - P.SIM["finish_margin_m"]
            strayed = (abs(x) > P.SIM["arena_limit_x"]
                       or abs(z) > P.SIM["arena_limit_z"])
            if (finished or strayed) and not args.no_reset:
                passes += int(finished)
                excursions += int(strayed and not finished)
                translation_field.setSFVec3f([start_xyz[0], start_xyz[1], start_xyz[2]])
                rotation_field.setSFRotation([0.0, 1.0, 0.0, start_yaw])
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
                "v_true": round(v_true, 4) if v_true is not None else None,
                "x": round(x, 4),
                "z": round(z, 4),
                "yaw": round(yaw, 4),
            })

            if viewer is not None and viewer.show(
                    frame, result, camera_meta,
                    {"vision_ms": vision_ms, "frame_ms": frame_ms}):
                stop_reason = "viewer-quit"
                break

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
        (log.dir / "run.json").write_text(
            json.dumps(log.meta, indent=2, default=str), encoding="utf-8")
        summary, stats = log.close(extra={
            "stop reason": stop_reason,
            "passes": passes,
            "arena excursions": excursions,
            "calibration issues": calibration_issues or "none",
            "wall clock": f"{time.perf_counter() - started:.1f} s",
        })
        print("[line_follower] " + json.dumps(stats, indent=2))
        print(f"[line_follower] summary: {summary}")
        # گزارش حتماً بعد از بستهشدن لاگر نوشته میشود، حتی هنگام استثناء.
        try:
            report_md, report_json = report_lib.write(log.dir)
            print(f"[line_follower] report: {report_md}")
        except Exception as exc:
            print(f"[line_follower] report failed: {exc!r}", file=sys.stderr)

    return 0


if __name__ == "__main__":
    raise SystemExit(main(sys.argv))
