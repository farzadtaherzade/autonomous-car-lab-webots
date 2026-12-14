"""One place for every number the line follower and its tools use.

Values come from the project ``.env`` through ``config.py``; the defaults below
are exactly the values the project used before configuration was centralised.
The camera and vehicle geometry mirrors ``tools/build_world.py``. If the two
ever drift, ``line_follower`` prints a warning and logs the mismatch in
``run.json`` instead of driving with a wrong calibration.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))

import config  # noqa: E402

# --- camera / mount (must match the generated world) ------------------------
# x forward, y up, z right in the robot frame.
CAMERA = {
    "translation": config.get_tuple("CAM_TRANSLATION", (0.15, 0.10, 0.0)),
    "pitch_deg": config.get_float("CAM_PITCH_DEG", 40.0),
    "hfov_deg": config.get_float("CAM_HFOV_DEG", 80.0),
    "width": config.get_int("CAM_WIDTH", 640),
    "height": config.get_int("CAM_HEIGHT", 480),
    "mount_height_m": config.get_float("CAM_MOUNT_HEIGHT_M", 0.185),
}

# --- camera enhancement (CLAHE + unsharp, applied before perception) -------
ENHANCE = {
    "enabled": config.get_bool("ENHANCE_ENABLED", True),
    "clip_limit": config.get_float("ENHANCE_CLIP_LIMIT", 2.0),
    "tiles_x": config.get_int("ENHANCE_TILES_X", 8),
    "tiles_y": config.get_int("ENHANCE_TILES_Y", 6),
    "unsharp_amount": config.get_float("ENHANCE_UNSHARP_AMOUNT", 0.6),
    "unsharp_sigma": config.get_float("ENHANCE_UNSHARP_SIGMA", 1.0),
    "unsharp_radius": config.get_int("ENHANCE_UNSHARP_RADIUS", 3),
}

# --- vehicle ---------------------------------------------------------------
VEHICLE = {
    "track_width_m": config.get_float("VEH_TRACK_WIDTH_M", 0.32),
    "wheel_radius_m": config.get_float("VEH_WHEEL_RADIUS_M", 0.05),
    "motor_sign": config.get_float("VEH_MOTOR_SIGN", 1.0),
}

# --- bird's eye view -------------------------------------------------------
BIRDSEYE = {
    "forward_min_m": config.get_float("BEV_FORWARD_MIN_M", 0.22),
    "forward_max_m": config.get_float("BEV_FORWARD_MAX_M", 0.72),
    "lateral_half_m": config.get_float("BEV_LATERAL_HALF_M", 0.30),
    "resolution_m": config.get_float("BEV_RESOLUTION_M", 0.005),
}

# --- the road/line model ---------------------------------------------------
SEGMENTATION = {
    "components": config.get_int("SEG_COMPONENTS", 3),
    "em_iterations": config.get_int("SEG_EM_ITERATIONS", 12),
    "init_percentiles": config.get_tuple("SEG_INIT_PERCENTILES", (5.0, 50.0, 95.0)),
    "min_sigma": config.get_float("SEG_MIN_SIGMA", 0.02),
    "far_row_prior": config.get_float("SEG_FAR_ROW_PRIOR", 0.55),
}

# --- path fit --------------------------------------------------------------
FIT = {
    "row_stride": config.get_int("FIT_ROW_STRIDE", 3),
    "irls_iterations": config.get_int("FIT_IRLS_ITERATIONS", 4),
    "huber_scale_m": config.get_float("FIT_HUBER_SCALE_M", 0.05),
    "mass_half": config.get_float("FIT_MASS_HALF", 4.0),
    "coverage_full": config.get_float("FIT_COVERAGE_FULL", 0.50),
    "residual_tolerance_m": config.get_float("FIT_RESIDUAL_TOLERANCE_M", 0.02),
}

# --- control ---------------------------------------------------------------
CONTROL = {
    "speed_max_mps": config.get_float("CTRL_SPEED_MAX_MPS", 0.50),
    "speed_min_mps": config.get_float("CTRL_SPEED_MIN_MPS", 0.14),
    "confidence_mid": config.get_float("CTRL_CONFIDENCE_MID", 0.35),
    "confidence_slope": config.get_float("CTRL_CONFIDENCE_SLOPE", 9.0),
    "lookahead_base_m": config.get_float("CTRL_LOOKAHEAD_BASE_M", 0.22),
    "lookahead_per_mps": config.get_float("CTRL_LOOKAHEAD_PER_MPS", 0.45),
    "lookahead_min_m": config.get_float("CTRL_LOOKAHEAD_MIN_M", 0.20),
    "lookahead_max_m": config.get_float("CTRL_LOOKAHEAD_MAX_M", 0.42),
    "error_distance_m": config.get_float("CTRL_ERROR_DISTANCE_M", 0.25),
    "lateral_kp": config.get_float("CTRL_LATERAL_KP", 6.0),
    "lateral_ki": config.get_float("CTRL_LATERAL_KI", 1.2),
    "integral_limit": config.get_float("CTRL_INTEGRAL_LIMIT", 0.30),
    "yaw_rate_limit": config.get_float("CTRL_YAW_RATE_LIMIT", 2.0),
    "wheel_speed_limit_mps": config.get_float("CTRL_WHEEL_SPEED_LIMIT_MPS", 0.62),
}

# --- yolo line detection ---------------------------------------------------
YOLO = {
    "imgsz": config.get_int("YOLO_IMGSZ", 320),
    "conf": config.get_float("YOLO_CONF", 0.25),
    "device": config.get_str("YOLO_DEVICE", "cuda"),
    "capture_poses": config.get_int("YOLO_CAPTURE_POSES", 40),
}

# --- post-run report and metrics -------------------------------------------
REPORT = {
    "tracemalloc": config.get_bool("REPORT_TRACEMALLOC", False),
    "percentile": config.get_float("GATE_P95", 95),
    "segments": config.get_int("GATE_SEGMENTS", 8),
    "detection_cut": config.get_float("GATE_DET_CONF", 0.25),
    "yaw_saturation": config.get_float("GATE_YAW_SATURATION", 1.99),
    "freshness_s": config.get_float("REPORT_FRESHNESS_S", 10),
    "max_logged_errors": config.get_int("REPORT_MAX_LOGGED_ERRORS", 10),
}

# --- logging ---------------------------------------------------------------
LOGGING = {
    "root": config.get_path("PATH_LOG_ROOT", "logs").name,
    "flush_every": config.get_int("LOG_FLUSH_EVERY", 25),
    "debug_frame_every": config.get_int("LOG_DEBUG_FRAME_EVERY", 40),
}

# --- Webots supervisor HUD (GUI-only) --------------------------------------
HUD = {
    "enabled": config.get_bool("HUD_ENABLED", True),
    "every": config.get_int("HUD_EVERY", 10),
    "x": config.get_float("HUD_X", 0.01),
    "y": config.get_float("HUD_Y", 0.02),
    "line_spacing": config.get_float("HUD_LINE_SPACING", 0.032),
    "size": config.get_float("HUD_SIZE", 0.045),
    "color": config.get_int("HUD_COLOR", 15268095),
    "warning_color": config.get_int("HUD_WARNING_COLOR", 16728128),
    "transparency": config.get_float("HUD_TRANSPARENCY", 0.15),
    "font": config.get_str("HUD_FONT", "Arial"),
}

# --- live camera viewer (optional, default off) ----------------------------
VIEW = {
    "enabled": config.get_bool("VIEW_ENABLED", False),
    "window_name": config.get_str("VIEW_WINDOW_NAME", "Autonomous Car - Vision Lab"),
    "panel_scale": config.get_float("VIEW_PANEL_SCALE", 1.0),
    "font_scale": config.get_float("VIEW_FONT_SCALE", 0.6),
    "font_thickness": config.get_int("VIEW_FONT_THICKNESS", 1),
    "line_spacing": config.get_int("VIEW_LINE_SPACING", 18),
    "text_x": config.get_int("VIEW_TEXT_X", 12),
    "block1_y": config.get_int("VIEW_BLOCK1_Y", 20),
    "block2_y": config.get_int("VIEW_BLOCK2_Y", 120),
    "block3_y": config.get_int("VIEW_BLOCK3_Y", 290),
    "block4_y": config.get_int("VIEW_BLOCK4_Y", 392),
    "color_text": config.get_tuple("VIEW_COLOR_TEXT", (255, 255, 255)),
    "color_primary": config.get_tuple("VIEW_COLOR_PRIMARY", (0, 255, 0)),
    "color_accent": config.get_tuple("VIEW_COLOR_ACCENT", (0, 255, 255)),
    "color_guide": config.get_tuple("VIEW_COLOR_GUIDE", (255, 0, 0)),
    "color_roi": config.get_tuple("VIEW_COLOR_ROI", (0, 165, 255)),
    "fps_window": config.get_int("VIEW_FPS_WINDOW", 30),
    "mask_threshold": config.get_float("VIEW_MASK_THRESHOLD", 0.5),
    "mask_thickness": config.get_int("VIEW_MASK_THICKNESS", 3),
    "snapshot_dir": config.get_path("VIEW_SNAPSHOT_DIR", "logs/viewer_snapshots"),
    "key_quit": config.get_str("VIEW_KEY_QUIT", "q").lower(),
    "key_snapshot": config.get_str("VIEW_KEY_SNAPSHOT", "s").lower(),
    "show_crosshair": config.get_bool("VIEW_SHOW_CROSSHAIR", True),
    "show_grid": config.get_bool("VIEW_SHOW_GRID", True),
    "show_enhanced": config.get_bool("VIEW_SHOW_ENHANCED", True),
}

TIMESTEP_MS = config.get_int("TIMESTEP_MS", 16)

# --- runtime paths ---------------------------------------------------------
PATHS = {
    "world": config.get_path("PATH_WORLD", "worlds/test_track.wbt"),
    "path_json": config.get_path("PATH_TRACK_JSON", "worlds/test_track.path.json"),
    "dataset_dir": config.get_path("PATH_DATASET_DIR", "datasets/line_synth"),
    "data_yaml": config.get_path("PATH_DATA_YAML", "datasets/line_synth/data.yaml"),
    "models_dir": config.get_path("PATH_MODELS_DIR", "controllers/line_follower/models"),
    "weights": config.get_path("PATH_WEIGHTS",
                               "controllers/line_follower/models/line_yolov8n_seg.pt"),
    "log_root": config.get_path("PATH_LOG_ROOT", "logs"),
    "latest_txt": config.get_path("PATH_LATEST_TXT", "logs/latest.txt"),
    "probe_out": config.get_path("PATH_PROBE_OUT", "logs/probe"),
    "webots_exe": config.get_path("PATH_WEBOTS_EXE",
                                  "C:/Program Files/Webots/msys64/ucrt64/bin/webots.exe"),
}

# --- simulation details ----------------------------------------------------
SIM = {
    "start_height_m": config.get_float("SIM_START_HEIGHT_M", 0.085),
    "finish_margin_m": config.get_float("SIM_FINISH_MARGIN_M", 0.25),
    "arena_limit_x": config.get_float("SIM_ARENA_LIMIT_X", 4.2),
    "arena_limit_z": config.get_float("SIM_ARENA_LIMIT_Z", 3.2),
    "capture_seed": config.get_int("SIM_CAPTURE_SEED", 7),
    "capture_lateral_m": config.get_float("SIM_CAPTURE_LATERAL_M", 0.15),
    "capture_yaw_deg": config.get_float("SIM_CAPTURE_YAW_DEG", 3.0),
    "capture_settle_steps": config.get_int("SIM_CAPTURE_SETTLE_STEPS", 5),
    "detector_default": config.get_str("SIM_DETECTOR_DEFAULT", "classical"),
    "max_steps_default": config.get_int("SIM_MAX_STEPS_DEFAULT", 0),
    "capture_at_step": config.get_int("SIM_CAPTURE_AT_STEP", 20),
    "cal_tolerance": config.get_float("SIM_CAL_TOLERANCE", 0.001),
    "start_tol_m": config.get_float("SIM_START_TOL_M", 0.05),
    "start_y_tol_m": config.get_float("SIM_START_Y_TOL_M", 0.05),
    "start_tol_deg": config.get_float("SIM_START_TOL_DEG", 3.0),
    "start_tilt_deg": config.get_float("SIM_START_TILT_DEG", 10.0),
    "status_every": config.get_int("SIM_STATUS_EVERY", 200),
}

# --- sim-to-real gate ------------------------------------------------------
GATE = {
    "det_conf": config.get_float("GATE_DET_CONF", 0.25),
    "mask_threshold": config.get_float("GATE_MASK_THRESHOLD", 0.5),
    "min_detection_rate": config.get_float("GATE_MIN_DETECTION_RATE", 0.9),
    "max_median_error_m": config.get_float("GATE_MAX_MEDIAN_ERROR_M", 0.02),
    "min_valid_fraction": config.get_float("GATE_MIN_VALID_FRACTION", 0.7),
}

# --- synthetic dataset -----------------------------------------------------
DATASET = {
    "train": config.get_int("DATA_TRAIN", 1200),
    "val": config.get_int("DATA_VAL", 200),
    "seed": config.get_int("DATA_SEED", 7),
    "render_w": config.get_int("DATA_RENDER_W", 320),
    "render_h": config.get_int("DATA_RENDER_H", 240),
    "output_w": config.get_int("DATA_OUTPUT_W", 640),
    "output_h": config.get_int("DATA_OUTPUT_H", 480),
    "fov_deg": config.get_float("DATA_FOV_DEG", 80.0),
    "class_line": config.get_int("DATA_CLASS_LINE", 0),
    "class_road": config.get_int("DATA_CLASS_ROAD", 1),
    "class_obstacle": config.get_int("DATA_CLASS_OBSTACLE", 2),
    "class_background": config.get_int("DATA_CLASS_BACKGROUND", 3),
    "color_line": config.get_tuple("DATA_COLOR_LINE", (0.06, 0.06, 0.06)),
    "color_road": config.get_tuple("DATA_COLOR_ROAD", (0.55, 0.55, 0.55)),
    "color_obstacle": config.get_tuple("DATA_COLOR_OBSTACLE", (0.55, 0.08, 0.05)),
    "color_floor": config.get_tuple("DATA_COLOR_FLOOR", (0.66, 0.66, 0.66)),
    "color_sky": config.get_tuple("DATA_COLOR_SKY", (0.35, 0.31, 0.27)),
    "color_orange": config.get_tuple("DATA_COLOR_ORANGE", (0.62, 0.35, 0.03)),
    "color_dark_check": config.get_tuple("DATA_COLOR_DARK_CHECK", (0.42, 0.42, 0.42)),
    "lateral_far_m": config.get_float("DATA_LATERAL_FAR_M", 0.60),
    "far_probability": config.get_float("DATA_FAR_PROBABILITY", 0.06),
    "lateral_m": config.get_float("DATA_LATERAL_M", 0.20),
    "yaw_jitter_deg": config.get_float("DATA_YAW_JITTER_DEG", 25.0),
    "pitch_jitter_deg": config.get_float("DATA_PITCH_JITTER_DEG", 4.0),
    "height_jitter_m": config.get_float("DATA_HEIGHT_JITTER_M", 0.015),
    "gamma_min": config.get_float("DATA_GAMMA_MIN", 0.85),
    "gamma_max": config.get_float("DATA_GAMMA_MAX", 1.15),
    "blur_probability": config.get_float("DATA_BLUR_PROBABILITY", 0.15),
    "jpeg_quality": config.get_int("DATA_JPEG_QUALITY", 92),
    "contour_min_area": config.get_float("DATA_CONTOUR_MIN_AREA", 12),
    "poly_epsilon": config.get_float("DATA_POLY_EPSILON", 1.5),
    "falloff": config.get_float("DATA_FALLOFF", 0.12),
    "falloff_range_m": config.get_float("DATA_FALLOFF_RANGE_M", 2.0),
    "fov_margin": config.get_float("DATA_FOV_MARGIN", 1.5),
    "checker_half_m": config.get_float("DATA_CHECKER_HALF_M", 0.04),
}

# --- training --------------------------------------------------------------
TRAIN = {
    "base": config.get_str("TRAIN_BASE_MODEL", "yolov8n-seg.pt"),
    "epochs": config.get_int("TRAIN_EPOCHS", 60),
    "imgsz": config.get_int("TRAIN_IMGSZ", 640),
    "batch": config.get_int("TRAIN_BATCH", 8),
    "device": config.get_str("TRAIN_DEVICE", "0"),
    "project": config.get_str("TRAIN_PROJECT", "runs"),
    "name": config.get_str("TRAIN_NAME", "line_seg"),
    "seed": config.get_int("TRAIN_SEED", 7),
    "workers": config.get_int("TRAIN_WORKERS", 0),
    "mosaic": config.get_float("TRAIN_MOSAIC", 0.0),
    "erasing": config.get_float("TRAIN_ERASING", 0.0),
    "fliplr": config.get_float("TRAIN_FLIPLR", 0.5),
    "hsv_h": config.get_float("TRAIN_HSV_H", 0.01),
    "hsv_s": config.get_float("TRAIN_HSV_S", 0.1),
    "hsv_v": config.get_float("TRAIN_HSV_V", 0.1),
}

# --- offline verification --------------------------------------------------
VERIFY = {
    "road_half": config.get_float("VERIFY_ROAD_HALF", 0.34),
    "line_half": config.get_float("VERIFY_LINE_HALF", 0.0225),
    "near": config.get_float("VERIFY_NEAR", 0.30),
    "far": config.get_float("VERIFY_FAR", 0.55),
    "max_a_error": config.get_float("VERIFY_MAX_A_ERROR", 0.12),
    "max_near_error": config.get_float("VERIFY_MAX_NEAR_ERROR", 0.008),
    "max_far_error": config.get_float("VERIFY_MAX_FAR_ERROR", 0.015),
    "max_residual": config.get_float("VERIFY_MAX_RESIDUAL", 0.012),
    "min_confidence": config.get_float("VERIFY_MIN_CONFIDENCE", 0.45),
    "dt": config.get_float("VERIFY_DT", 0.016),
    "noise": config.get_float("VERIFY_NOISE", 0.02),
    "rng_seed": config.get_int("VERIFY_RNG_SEED", 7),
}

# --- world generator scalars -----------------------------------------------
WORLD = {
    "arena_x": config.get_float("WORLD_ARENA_X", 8.0),
    "arena_z": config.get_float("WORLD_ARENA_Z", 6.0),
    "road_width": config.get_float("WORLD_ROAD_WIDTH", 0.68),
    "line_width": config.get_float("WORLD_LINE_WIDTH", 0.045),
    "road_top": config.get_float("WORLD_ROAD_TOP", 0.0012),
    "road_thickness": config.get_float("WORLD_ROAD_THICKNESS", 0.0010),
    "line_thickness": config.get_float("WORLD_LINE_THICKNESS", 0.0010),
    "cam_x": config.get_float("WORLD_CAM_X", 0.15),
    "cam_y": config.get_float("WORLD_CAM_Y", 0.10),
    "cam_pitch_deg": config.get_float("WORLD_CAM_PITCH_DEG", 40.0),
    "cam_roll_deg": config.get_float("WORLD_CAM_ROLL_DEG", 270.0),
    "cam_hfov_deg": config.get_float("WORLD_CAM_HFOV_DEG", 80.0),
    "cam_width": config.get_int("WORLD_CAM_WIDTH", 640),
    "cam_height": config.get_int("WORLD_CAM_HEIGHT", 480),
    "start_x": config.get_float("WORLD_START_X", -3.15),
    "start_z": config.get_float("WORLD_START_Z", 2.20),
    "start_yaw": config.get_float("WORLD_START_YAW", 1.5707963),
    "timestep_ms": config.get_int("WORLD_TIMESTEP_MS", 16),
    "motor_max_velocity": config.get_float("WORLD_MOTOR_MAX_VELOCITY", 20.0),
    "motor_max_torque": config.get_float("WORLD_MOTOR_MAX_TORQUE", 0.8),
    "wheel_radius": config.get_float("WORLD_WHEEL_RADIUS", 0.05),
    "wheel_y": config.get_float("WORLD_WHEEL_Y", -0.035),
    "wheel_width": config.get_float("WORLD_WHEEL_WIDTH", 0.03),
    "track_width": config.get_float("WORLD_TRACK_WIDTH", 0.32),
    "body_length": config.get_float("WORLD_BODY_LENGTH", 0.30),
    "body_height": config.get_float("WORLD_BODY_HEIGHT", 0.12),
    "body_width": config.get_float("WORLD_BODY_WIDTH", 0.28),
    "skid_x": config.get_float("WORLD_SKID_X", 0.12),
    "skid_radius": config.get_float("WORLD_SKID_RADIUS", 0.03),
    "obstacle_mass": config.get_float("WORLD_OBSTACLE_MASS", 0.2),
    "wheel_mass": config.get_float("WORLD_WHEEL_MASS", 0.1),
    "skid_mass": config.get_float("WORLD_SKID_MASS", 0.01),
    "body_mass": config.get_float("WORLD_BODY_MASS", 1.0),
    "joint_gap_max": config.get_float("WORLD_JOINT_GAP_MAX", 0.10),
    "validation_gap_max": config.get_float("WORLD_VALIDATION_GAP_MAX", 0.25),
    "terminal_gap_min": config.get_float("WORLD_TERMINAL_GAP_MIN", 0.25),
}


def camera_rotation(pitch_deg: float = CAMERA["pitch_deg"]):
    """3x3 rotation whose columns are the camera axes in the robot frame.

    Kept for compatibility with older scripts; Webots cameras look along +X.
    """
    p = math.radians(pitch_deg)
    c, s = math.cos(p), math.sin(p)
    return [
        [0.0, s, -c],
        [0.0, c, s],
        [1.0, 0.0, 0.0],
    ]
