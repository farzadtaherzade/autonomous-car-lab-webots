#include "lab/params.hpp"

namespace lab {

Params Params::load(const Config& config) {
  Params p;
  auto& c = p.camera;
  c.translation = config.getTuple("CAM_TRANSLATION", c.translation);
  c.pitch_deg = config.getDouble("CAM_PITCH_DEG", c.pitch_deg);
  c.hfov_deg = config.getDouble("CAM_HFOV_DEG", c.hfov_deg);
  c.width = config.getInt("CAM_WIDTH", c.width);
  c.height = config.getInt("CAM_HEIGHT", c.height);
  c.mount_height_m = config.getDouble("CAM_MOUNT_HEIGHT_M", c.mount_height_m);

  auto& e = p.enhance;
  e.enabled = config.getBool("ENHANCE_ENABLED", e.enabled);
  e.clip_limit = config.getDouble("ENHANCE_CLIP_LIMIT", e.clip_limit);
  e.tiles_x = config.getInt("ENHANCE_TILES_X", e.tiles_x);
  e.tiles_y = config.getInt("ENHANCE_TILES_Y", e.tiles_y);
  e.unsharp_amount = config.getDouble("ENHANCE_UNSHARP_AMOUNT", e.unsharp_amount);
  e.unsharp_sigma = config.getDouble("ENHANCE_UNSHARP_SIGMA", e.unsharp_sigma);
  e.unsharp_radius = config.getInt("ENHANCE_UNSHARP_RADIUS", e.unsharp_radius);

  auto& v = p.vehicle;
  v.track_width_m = config.getDouble("VEH_TRACK_WIDTH_M", v.track_width_m);
  v.wheel_radius_m = config.getDouble("VEH_WHEEL_RADIUS_M", v.wheel_radius_m);
  v.motor_sign = config.getDouble("VEH_MOTOR_SIGN", v.motor_sign);

  auto& b = p.birdseye;
  b.forward_min_m = config.getDouble("BEV_FORWARD_MIN_M", b.forward_min_m);
  b.forward_max_m = config.getDouble("BEV_FORWARD_MAX_M", b.forward_max_m);
  b.lateral_half_m = config.getDouble("BEV_LATERAL_HALF_M", b.lateral_half_m);
  b.resolution_m = config.getDouble("BEV_RESOLUTION_M", b.resolution_m);

  auto& s = p.segmentation;
  s.components = config.getInt("SEG_COMPONENTS", s.components);
  s.em_iterations = config.getInt("SEG_EM_ITERATIONS", s.em_iterations);
  s.init_percentiles = config.getTuple("SEG_INIT_PERCENTILES", s.init_percentiles);
  s.min_sigma = config.getDouble("SEG_MIN_SIGMA", s.min_sigma);
  s.far_row_prior = config.getDouble("SEG_FAR_ROW_PRIOR", s.far_row_prior);

  auto& f = p.fit;
  f.row_stride = config.getInt("FIT_ROW_STRIDE", f.row_stride);
  f.irls_iterations = config.getInt("FIT_IRLS_ITERATIONS", f.irls_iterations);
  f.huber_scale_m = config.getDouble("FIT_HUBER_SCALE_M", f.huber_scale_m);
  f.mass_half = config.getDouble("FIT_MASS_HALF", f.mass_half);
  f.coverage_full = config.getDouble("FIT_COVERAGE_FULL", f.coverage_full);
  f.residual_tolerance_m = config.getDouble("FIT_RESIDUAL_TOLERANCE_M",
                                            f.residual_tolerance_m);

  auto& ctl = p.control;
  ctl.speed_max_mps = config.getDouble("CTRL_SPEED_MAX_MPS", ctl.speed_max_mps);
  ctl.speed_min_mps = config.getDouble("CTRL_SPEED_MIN_MPS", ctl.speed_min_mps);
  ctl.confidence_mid = config.getDouble("CTRL_CONFIDENCE_MID", ctl.confidence_mid);
  ctl.confidence_slope = config.getDouble("CTRL_CONFIDENCE_SLOPE", ctl.confidence_slope);
  ctl.lookahead_base_m = config.getDouble("CTRL_LOOKAHEAD_BASE_M", ctl.lookahead_base_m);
  ctl.lookahead_per_mps = config.getDouble("CTRL_LOOKAHEAD_PER_MPS", ctl.lookahead_per_mps);
  ctl.lookahead_min_m = config.getDouble("CTRL_LOOKAHEAD_MIN_M", ctl.lookahead_min_m);
  ctl.lookahead_max_m = config.getDouble("CTRL_LOOKAHEAD_MAX_M", ctl.lookahead_max_m);
  ctl.error_distance_m = config.getDouble("CTRL_ERROR_DISTANCE_M", ctl.error_distance_m);
  ctl.lateral_kp = config.getDouble("CTRL_LATERAL_KP", ctl.lateral_kp);
  ctl.lateral_ki = config.getDouble("CTRL_LATERAL_KI", ctl.lateral_ki);
  ctl.integral_limit = config.getDouble("CTRL_INTEGRAL_LIMIT", ctl.integral_limit);
  ctl.yaw_rate_limit = config.getDouble("CTRL_YAW_RATE_LIMIT", ctl.yaw_rate_limit);
  ctl.wheel_speed_limit_mps = config.getDouble("CTRL_WHEEL_SPEED_LIMIT_MPS",
                                               ctl.wheel_speed_limit_mps);

  p.yolo.imgsz = config.getInt("YOLO_IMGSZ", p.yolo.imgsz);
  p.yolo.conf = config.getDouble("YOLO_CONF", p.yolo.conf);
  p.yolo.device = config.get("YOLO_DEVICE", p.yolo.device);
  p.yolo.capture_poses = config.getInt("YOLO_CAPTURE_POSES", p.yolo.capture_poses);
  p.yolo.class_line = config.getInt("DATA_CLASS_LINE", p.yolo.class_line);

  p.logging.root = config.get("LOG_ROOT", p.logging.root);
  p.logging.flush_every = config.getInt("LOG_FLUSH_EVERY", p.logging.flush_every);
  p.logging.debug_frame_every = config.getInt("LOG_DEBUG_FRAME_EVERY",
                                               p.logging.debug_frame_every);

  auto& h = p.hud;
  h.enabled = config.getBool("HUD_ENABLED", h.enabled);
  h.every = config.getInt("HUD_EVERY", h.every);
  h.x = config.getDouble("HUD_X", h.x);
  h.y = config.getDouble("HUD_Y", h.y);
  h.line_spacing = config.getDouble("HUD_LINE_SPACING", h.line_spacing);
  h.size = config.getDouble("HUD_SIZE", h.size);
  h.color = config.getInt("HUD_COLOR", h.color);
  h.warning_color = config.getInt("HUD_WARNING_COLOR", h.warning_color);
  h.transparency = config.getDouble("HUD_TRANSPARENCY", h.transparency);
  h.font = config.get("HUD_FONT", h.font);

  auto& sim = p.sim;
  sim.start_height_m = config.getDouble("SIM_START_HEIGHT_M", sim.start_height_m);
  sim.finish_margin_m = config.getDouble("SIM_FINISH_MARGIN_M", sim.finish_margin_m);
  sim.arena_limit_x = config.getDouble("SIM_ARENA_LIMIT_X", sim.arena_limit_x);
  sim.arena_limit_z = config.getDouble("SIM_ARENA_LIMIT_Z", sim.arena_limit_z);
  sim.capture_seed = config.getInt("SIM_CAPTURE_SEED", sim.capture_seed);
  sim.capture_lateral_m = config.getDouble("SIM_CAPTURE_LATERAL_M", sim.capture_lateral_m);
  sim.capture_yaw_deg = config.getDouble("SIM_CAPTURE_YAW_DEG", sim.capture_yaw_deg);
  sim.capture_settle_steps = config.getInt("SIM_CAPTURE_SETTLE_STEPS",
                                            sim.capture_settle_steps);
  sim.detector_default = config.get("SIM_DETECTOR_DEFAULT", sim.detector_default);
  sim.max_steps_default = config.getInt("SIM_MAX_STEPS_DEFAULT", sim.max_steps_default);
  sim.capture_at_step = config.getInt("SIM_CAPTURE_AT_STEP", sim.capture_at_step);
  sim.cal_tolerance = config.getDouble("SIM_CAL_TOLERANCE", sim.cal_tolerance);
  sim.start_tol_m = config.getDouble("SIM_START_TOL_M", sim.start_tol_m);
  sim.start_y_tol_m = config.getDouble("SIM_START_Y_TOL_M", sim.start_y_tol_m);
  sim.start_tol_deg = config.getDouble("SIM_START_TOL_DEG", sim.start_tol_deg);
  sim.start_tilt_deg = config.getDouble("SIM_START_TILT_DEG", sim.start_tilt_deg);
  sim.status_every = config.getInt("SIM_STATUS_EVERY", sim.status_every);

  p.report.tracemalloc = config.getBool("REPORT_TRACEMALLOC", p.report.tracemalloc);
  p.report.percentile = config.getDouble("GATE_P95", p.report.percentile);
  p.report.segments = config.getInt("GATE_SEGMENTS", p.report.segments);
  p.report.detection_cut = config.getDouble("GATE_DET_CONF", p.report.detection_cut);
  p.report.yaw_saturation = config.getDouble("GATE_YAW_SATURATION",
                                             p.report.yaw_saturation);

  p.paths.world = config.getPath("PATH_WORLD", "worlds/test_track.wbt");
  p.paths.path_json = config.getPath("PATH_TRACK_JSON", "worlds/test_track.path.json");
  p.paths.weights = config.getPath(
      "PATH_WEIGHTS", "controllers/line_follower/models/line_yolov8n_seg.pt");
  p.paths.log_root = config.getPath("PATH_LOG_ROOT", "logs");
  return p;
}

}  // namespace lab
