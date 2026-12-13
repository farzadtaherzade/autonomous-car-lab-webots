#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "lab/math_constants.hpp"
#include "lab/birdseye.hpp"
#include "lab/calibration.hpp"
#include "lab/config.hpp"
#include "lab/control.hpp"
#include "lab/hud.hpp"
#include "lab/logger.hpp"
#include "lab/params.hpp"
#include "lab/perception.hpp"
#include "lab/report.hpp"
#include "lab/sha256.hpp"
#include "lab/track.hpp"
#include "lab/webots_iface.hpp"

namespace fs = std::filesystem;
using nlohmann::ordered_json;
using namespace lab;

namespace {

struct Args {
  int max_steps{0};
  std::string tag;
  std::string detector{"classical"};
  std::string capture_frame;
  int capture_at_step{20};
  bool capture_only{false};
  bool no_reset{false};
  bool viewer{false};
  fs::path path_json;
  fs::path model;
};

std::vector<std::string> splitTokens(const std::string& text) {
  std::vector<std::string> out;
  std::istringstream in(text);
  std::string token;
  while (in >> token) out.push_back(token);
  return out;
}

Args parseArgs(int argc, char** argv, const Params& params, const fs::path& root) {
  Args args;
  args.path_json = params.paths.path_json;
  args.model = params.paths.weights;
  args.detector = params.sim.detector_default;
  args.max_steps = params.sim.max_steps_default;
  args.capture_at_step = params.sim.capture_at_step;
  std::vector<std::string> tokens;
  if (const char* extra = std::getenv("LINE_FOLLOWER_ARGS")) {
    auto split = splitTokens(extra);
    tokens.insert(tokens.end(), split.begin(), split.end());
  }
  for (int i = 1; i < argc; ++i) tokens.emplace_back(argv[i]);
  for (size_t i = 0; i < tokens.size(); ++i) {
    const std::string& key = tokens[i];
    auto next = [&]() -> std::string {
      return i + 1 < tokens.size() ? tokens[++i] : std::string();
    };
    if (key == "--max-steps") args.max_steps = std::stoi(next());
    else if (key == "--tag") args.tag = next();
    else if (key == "--detector") args.detector = next();
    else if (key == "--model") args.model = next();
    else if (key == "--path-json") args.path_json = next();
    else if (key == "--capture-frame") args.capture_frame = next();
    else if (key == "--capture-at-step") args.capture_at_step = std::stoi(next());
    else if (key == "--capture-only") args.capture_only = true;
    else if (key == "--no-reset") args.no_reset = true;
    else if (key == "--viewer") args.viewer = true;
  }
  if (args.path_json.is_relative()) args.path_json = root / args.path_json;
  if (!args.model.empty() && args.model.is_relative()) args.model = root / args.model;
  return args;
}

double poseYaw(const std::vector<double>& orientation) {
  return std::atan2(-orientation[6], orientation[0]);
}

struct PoseError {
  double position_m{0.0};
  double height_m{0.0};
  double yaw_deg{0.0};
  double tilt_deg{0.0};
  std::vector<double> loaded_xyz;
  std::vector<double> expected_xyz;
  double loaded_yaw_deg{0.0};
  double expected_yaw_deg{0.0};
};

PoseError startPoseError(const std::vector<double>& position,
                         const std::vector<double>& orientation,
                         const std::vector<double>& expected,
                         double expected_yaw) {
  PoseError error;
  error.loaded_xyz = position;
  error.expected_xyz = expected;
  error.position_m = std::hypot(position[0] - expected[0], position[2] - expected[2]);
  error.height_m = std::abs(position[1] - expected[1]);
  const double yaw = poseYaw(orientation);
  error.loaded_yaw_deg = yaw * 180.0 / lab::kPi;
  error.expected_yaw_deg = expected_yaw * 180.0 / lab::kPi;
  error.yaw_deg = std::abs(std::atan2(std::sin(yaw - expected_yaw),
                                      std::cos(yaw - expected_yaw))) * 180.0 / lab::kPi;
  error.tilt_deg = std::acos(std::clamp(orientation[4], -1.0, 1.0)) * 180.0 / lab::kPi;
  return error;
}

void teleportToStart(lab::WebotsApi& api, webots::Node* node,
                     const std::vector<double>& start_xyz, double start_yaw) {
  api.setNodeTranslation(node, start_xyz);
  api.setNodeRotation(node, {0.0, 1.0, 0.0, start_yaw});
  api.zeroNodeVelocity(node, "linearVelocity");
  api.zeroNodeVelocity(node, "angularVelocity");
}

void writePpm(const fs::path& path, const std::vector<uint8_t>& frame,
              int width, int height) {
  std::ofstream out(path, std::ios::binary);
  out << "P6\n" << width << " " << height << "\n255\n";
  out.write(reinterpret_cast<const char*>(frame.data()), frame.size());
}

std::string sourceHash(const fs::path& root) {
  lab::Sha256 digest;
  const fs::path controller = root / "controllers" / "line_follower";
  for (const char* name : {"line_follower.py", "perception.py", "control.py",
                           "track.py", "params.py", "logger.py", "report.py",
                           "calibration.py", "yolo_perception.py", "viewer.py",
                           "hud.py"}) {
    const fs::path path = controller / name;
    std::ifstream in(path, std::ios::binary);
    if (!in) continue;
    digest.update(std::string(std::istreambuf_iterator<char>(in),
                              std::istreambuf_iterator<char>()));
  }
  const fs::path config = root / "config.py";
  std::ifstream in(config, std::ios::binary);
  if (in) {
    digest.update(std::string(std::istreambuf_iterator<char>(in),
                              std::istreambuf_iterator<char>()));
  }
  return digest.hex().substr(0, 16);
}

ordered_json paramsJson(const Params& p) {
  ordered_json out;
  out["camera"] = {{"translation", p.camera.translation},
                   {"pitch_deg", p.camera.pitch_deg},
                   {"hfov_deg", p.camera.hfov_deg},
                   {"width", p.camera.width},
                   {"height", p.camera.height},
                   {"mount_height_m", p.camera.mount_height_m}};
  out["vehicle"] = {{"track_width_m", p.vehicle.track_width_m},
                    {"wheel_radius_m", p.vehicle.wheel_radius_m},
                    {"motor_sign", p.vehicle.motor_sign}};
  out["birdseye"] = {{"forward_min_m", p.birdseye.forward_min_m},
                     {"forward_max_m", p.birdseye.forward_max_m},
                     {"lateral_half_m", p.birdseye.lateral_half_m},
                     {"resolution_m", p.birdseye.resolution_m}};
  out["segmentation"] = {{"components", p.segmentation.components},
                         {"em_iterations", p.segmentation.em_iterations},
                         {"init_percentiles", p.segmentation.init_percentiles},
                         {"min_sigma", p.segmentation.min_sigma},
                         {"far_row_prior", p.segmentation.far_row_prior}};
  out["fit"] = {{"row_stride", p.fit.row_stride},
                {"irls_iterations", p.fit.irls_iterations},
                {"huber_scale_m", p.fit.huber_scale_m},
                {"mass_half", p.fit.mass_half},
                {"coverage_full", p.fit.coverage_full},
                {"residual_tolerance_m", p.fit.residual_tolerance_m}};
  out["control"] = {{"speed_max_mps", p.control.speed_max_mps},
                    {"speed_min_mps", p.control.speed_min_mps},
                    {"confidence_mid", p.control.confidence_mid},
                    {"confidence_slope", p.control.confidence_slope},
                    {"lookahead_base_m", p.control.lookahead_base_m},
                    {"lookahead_per_mps", p.control.lookahead_per_mps},
                    {"lookahead_min_m", p.control.lookahead_min_m},
                    {"lookahead_max_m", p.control.lookahead_max_m},
                    {"error_distance_m", p.control.error_distance_m},
                    {"lateral_kp", p.control.lateral_kp},
                    {"lateral_ki", p.control.lateral_ki},
                    {"integral_limit", p.control.integral_limit},
                    {"yaw_rate_limit", p.control.yaw_rate_limit},
                    {"wheel_speed_limit_mps", p.control.wheel_speed_limit_mps}};
  out["yolo"] = {{"imgsz", p.yolo.imgsz}, {"conf", p.yolo.conf},
                 {"device", p.yolo.device}, {"capture_poses", p.yolo.capture_poses}};
  out["logging"] = {{"root", p.logging.root},
                    {"flush_every", p.logging.flush_every},
                    {"debug_frame_every", p.logging.debug_frame_every}};
  out["report"] = {{"tracemalloc", p.report.tracemalloc},
                   {"percentile", p.report.percentile},
                   {"segments", p.report.segments},
                   {"detection_cut", p.report.detection_cut},
                   {"yaw_saturation", p.report.yaw_saturation}};
  out["hud"] = {{"enabled", p.hud.enabled}, {"every", p.hud.every},
                {"x", p.hud.x}, {"y", p.hud.y},
                {"line_spacing", p.hud.line_spacing}, {"size", p.hud.size},
                {"color", p.hud.color}, {"warning_color", p.hud.warning_color},
                {"transparency", p.hud.transparency}, {"font", p.hud.font}};
  out["sim"] = {{"start_height_m", p.sim.start_height_m},
                {"detector_default", p.sim.detector_default},
                {"max_steps_default", p.sim.max_steps_default},
                {"status_every", p.sim.status_every}};
  return out;
}

double pyRound(double value, int digits) {
  if (!std::isfinite(value)) return value;
  const double scale = std::pow(10.0, digits);
  return std::nearbyint(value * scale) / scale;
}

std::vector<std::string> hudLines(const Args& args, const std::string& project,
                                  const std::string& world, const std::string& source,
                                  const CameraMeta& meta, double confidence,
                                  double error, double progress, const std::string& status) {
  std::ostringstream camera;
  camera << "camera: mount " << meta.mount[0] << " " << meta.mount[1] << " "
         << meta.mount[2] << " p/r/y " << std::fixed << std::setprecision(1)
         << meta.pitch_deg << "/" << meta.roll_deg << "/" << meta.yaw_deg;
  std::ostringstream tracking;
  tracking << "conf " << std::fixed << std::setprecision(3) << confidence
           << " err " << std::setprecision(1) << error * 1000.0
           << " mm progress " << progress << " m";
  return {"Autonomous Car Vision Lab", "project: " + project, "world: " + world,
          "controller: line_follower · detector: " + args.detector,
          "source: " + source, camera.str(), tracking.str(), "status: " + status};
}

}  // namespace

int main(int argc, char** argv) {
  const fs::path root = fs::path(__FILE__).parent_path().parent_path().parent_path();
  lab::Config config(root);
  Params params = Params::load(config);
  Args args = parseArgs(argc, argv, params, root);

  lab::WebotsApi api;
  api.enableCamera(api.basicTimeStep());
  api.setMotorPositionInf();
  api.setMotorVelocity(0.0, 0.0);

  Course course = Course::fromJson(args.path_json);
  const std::vector<double> start_xyz = {
      course.startX(), params.sim.start_height_m, course.startZ()};

  webots::Node* self = api.self();
  PoseError guard = startPoseError(api.nodePosition(self), api.nodeOrientation(self),
                                   start_xyz, course.startYaw());
  bool guard_reset = guard.position_m > params.sim.start_tol_m ||
                     guard.height_m > params.sim.start_y_tol_m ||
                     guard.yaw_deg > params.sim.start_tol_deg ||
                     guard.tilt_deg > params.sim.start_tilt_deg;
  if (guard_reset) {
    std::cerr << "[line_follower] START POSE MISMATCH - world saved mid-run\n";
    std::cerr << "[line_follower] loaded " << guard.position_m * 1000.0
              << " mm / " << guard.yaw_deg << " deg from authored start\n";
    teleportToStart(api, self, start_xyz, course.startYaw());
    api.step(api.basicTimeStep());
  }

  const std::vector<double> robot_position = api.nodePosition(self);
  const std::vector<double> robot_orientation = api.nodeOrientation(self);
  const std::vector<double> camera_position = api.nodePosition(api.cameraNode());
  const std::vector<double> camera_orientation =
      api.nodeOrientation(api.cameraNode());
  lab::Calibration cal = lab::measure(
      robot_position.data(), robot_orientation.data(),
      camera_position.data(), camera_orientation.data(),
      Eigen::Vector3d(params.camera.translation[0], params.camera.translation[1],
                      params.camera.translation[2]));
  std::cout << "[line_follower] " << lab::describe(cal) << "\n";
  CameraMeta meta = lab::displayMeta(cal);

  const double focal = (params.camera.width / 2.0) /
                       std::tan(api.cameraFov() / 2.0);
  Eigen::Matrix3d rot = cal.rot;
  Birdseye bev(params.camera, params.birdseye, rot, cal.mount, cal.height, focal);
  const Eigen::VectorXf prior = bev.rowPrior(params.segmentation.far_row_prior);

  const std::string world_path = api.worldPath();
  const std::string world_name = fs::path(world_path).filename().string();
  const std::string source = sourceHash(root);
  std::cout << "[program] project: " << root.string() << "\n"
            << "[program] world: " << world_path << "\n"
            << "[program] detector: " << args.detector << " source " << source << "\n";
  if (world_path.find("autonomous-car-lab/") != std::string::npos &&
      world_path.find("autonomous-car-lab-webots/") == std::string::npos) {
    std::cerr << "[program] WARNING: old autonomous-car-lab copy detected\n";
  }

  ordered_json logger_meta;
  logger_meta["controller"] = "line_follower";
  logger_meta["world"] = world_path;
  logger_meta["world_name"] = world_name;
  logger_meta["source_hash"] = source;
  logger_meta["startup_guard"] = {
      {"action", guard_reset ? "reset" : "ok"},
      {"position_m", guard.position_m},
      {"yaw_deg", guard.yaw_deg},
      {"tilt_deg", guard.tilt_deg}};
  logger_meta["args"] = {
      {"max_steps", args.max_steps}, {"tag", args.tag},
      {"detector", args.detector}, {"path_json", args.path_json.string()},
      {"capture_frame", args.capture_frame}, {"capture_only", args.capture_only},
      {"no_reset", args.no_reset}};
  logger_meta["course_points"] = static_cast<int>(course.points().size() / 2);
  logger_meta["detector_info"] = ordered_json::object();
  logger_meta["device"] = nullptr;
  logger_meta["memory_baseline_mb"] = nullptr;
  logger_meta["memory_after_model_mb"] = nullptr;
  logger_meta["memory_end_mb"] = nullptr;
  logger_meta["model"] = nullptr;
  logger_meta["model_hash"] = nullptr;
  logger_meta["warm_up_ms"] = nullptr;
  logger_meta["params"] = paramsJson(params);
  logger_meta["detector"] = args.detector;
  logger_meta["timestep_ms"] = api.basicTimeStep();
  logger_meta["devices"] = {"front_camera", "left_motor", "right_motor"};
  logger_meta["course_length_m"] = course.length();
  logger_meta["calibration_issues"] = {};
  logger_meta["camera_measured"] = {
      {"mount_m", meta.mount}, {"pitch_deg", meta.pitch_deg},
      {"reading", meta.reading}, {"offset_error_mm", meta.mount_error_m * 1000.0}};

  RunLogger logger(root / params.paths.log_root, logger_meta, args.tag,
                   params.logging.flush_every);

  Hud hud([&](int id, const std::string& text, double x, double y, double size,
              int colour, double transparency, const std::string& font) {
    api.setLabel(id, text, x, y, size, colour, transparency, font);
  }, params.hud);

  std::string status = guard_reset ? "START POSE RESET" : "driving";
  std::string stop_reason = "max-steps";

  int step = 0;
  int passes = 0;
  int excursions = 0;
  double integral = 0.0;
  double progress_total = 0.0;
  std::vector<double> last_position = start_xyz;
  double last_time = api.time();
  bool captured = false;
  const auto started = std::chrono::steady_clock::now();

  try {
    while (true) {
      const auto frame_started = std::chrono::steady_clock::now();
      if (api.step(api.basicTimeStep()) == -1) {
        stop_reason = "simulation ended";
        break;
      }
      if (args.max_steps && step >= args.max_steps) {
        stop_reason = "max-steps reached";
        break;
      }

      int width = 0, height = 0;
      const unsigned char* raw = api.image(width, height);
      if (!raw) {
        ++step;
        continue;
      }
      std::vector<uint8_t> frame(static_cast<size_t>(width) * height * 3);
      for (int i = 0; i < width * height; ++i) {
        frame[3 * i] = raw[4 * i];
        frame[3 * i + 1] = raw[4 * i + 1];
        frame[3 * i + 2] = raw[4 * i + 2];
      }

      if (!captured && !args.capture_frame.empty() && step >= args.capture_at_step) {
        writePpm(args.capture_frame, frame, width, height);
        captured = true;
        if (args.capture_only) {
          stop_reason = "capture-only";
          break;
        }
      }

      const auto vision_start = std::chrono::steady_clock::now();
      PerceptionResult result = perceive(frame.data(), bev, prior,
                                         params.segmentation, params.fit);
      const double vision_ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - vision_start).count();
      ControlResult command = lab::command(result.fit, result.fit.confidence,
                                           integral, api.basicTimeStep() / 1000.0,
                                           params.control, params.vehicle);
      integral = command.integral;
      api.setMotorVelocity(command.left_motor_rad_s, command.right_motor_rad_s);

      const std::vector<double> position = api.nodePosition(self);
      const std::vector<double> orientation = api.nodeOrientation(self);
      const double x = position[0], z = position[2];
      const double yaw = poseYaw(orientation);
      const Projection truth = course.project(x, z);
      const double now = api.time();
      const double travelled = std::hypot(x - last_position[0], z - last_position[2]);
      const std::optional<double> v_true = now > last_time
          ? std::optional<double>(travelled / (now - last_time)) : std::nullopt;
      progress_total += travelled;
      last_position = position;
      last_time = now;
      const double progress_s = truth.s + passes * course.length();

      const bool finished = truth.s >= course.length() - params.sim.finish_margin_m;
      const bool strayed = std::abs(x) > params.sim.arena_limit_x ||
                           std::abs(z) > params.sim.arena_limit_z;
      if ((finished || strayed) && !args.no_reset) {
        passes += finished ? 1 : 0;
        excursions += strayed && !finished ? 1 : 0;
        teleportToStart(api, self, start_xyz, course.startYaw());
        integral = 0.0;
        last_position = start_xyz;
        last_time = api.time();
        ++step;
        continue;
      }

      status = result.fit.confidence < 0.35 ? "LOW CONFIDENCE" : "driving";
      if (guard_reset && step < 20) status = "START POSE RESET";
      const double frame_ms = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - frame_started).count();

      FrameRow row;
      row.step = step;
      row.t = pyRound(now, 4);
      row.conf = pyRound(result.fit.confidence, 4);
      row.n_points = result.fit.n_points;
      row.residual_m = pyRound(result.fit.residual_m, 5);
      row.lat_err_fit_m = pyRound(result.fit.c, 5);
      row.lat_err_true_m = pyRound(truth.lateral, 5);
      row.curvature = pyRound(command.curvature, 4);
      row.omega = pyRound(command.omega, 4);
      row.speed = pyRound(command.speed_mps, 4);
      row.v_left = pyRound(command.v_left_mps, 4);
      row.v_right = pyRound(command.v_right_mps, 4);
      row.vision_ms = pyRound(vision_ms, 3);
      row.frame_ms = pyRound(frame_ms, 3);
      row.progress_m = pyRound(progress_s, 4);
      row.laps = passes;
      row.mu_dark = pyRound(result.segmentation.mu_dark, 4);
      row.mu_light = pyRound(result.segmentation.mu_light, 4);
      row.x = pyRound(x, 4);
      row.z = pyRound(z, 4);
      row.yaw = pyRound(yaw, 4);
      row.coverage = pyRound(result.fit.coverage, 4);
      row.v_true = v_true ? std::optional<double>(pyRound(*v_true, 4))
                          : std::nullopt;
      logger.step(row);

      if (hud.enabled() && step % std::max(1, params.hud.every) == 0) {
        hud.show(hudLines(args, root.filename().string(), world_name, source, meta,
                          result.fit.confidence, result.fit.c, progress_s, status),
                  status == "START POSE RESET");
      }
      if (params.sim.status_every && step % params.sim.status_every == 0) {
        std::cout << "[status] step " << step << " conf " << result.fit.confidence
                  << " err " << result.fit.c * 1000.0 << " mm progress "
                  << progress_s << " m laps " << passes << "\n";
      }
      ++step;
    }
  } catch (const std::exception& exc) {
    stop_reason = "interrupted";
    std::cerr << "[line_follower] fatal: " << exc.what() << "\n";
  }

  api.setMotorVelocity(0.0, 0.0);
  hud.clear();
  const double wall_s = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - started).count();
  ordered_json final_meta;
  final_meta["steps"] = logger.steps();
  final_meta["wall_time_s"] = pyRound(wall_s, 2);
  logger.finish(final_meta, {
      {"stop reason", stop_reason},
      {"passes", passes},
      {"arena excursions", excursions},
      {"calibration issues", "none"},
      {"wall clock", std::to_string(static_cast<int>(std::nearbyint(wall_s))) + " s"},
  });
  writeReport(logger.dir(), params.report);
  std::cout << "[line_follower] summary: " << logger.dir().string() << "\n";
  return 0;
}
