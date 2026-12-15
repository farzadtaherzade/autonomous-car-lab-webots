#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#ifdef __linux__
#include <ctime>
#include <unistd.h>
#endif
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "lab/math_constants.hpp"
#include "lab/birdseye.hpp"
#include "lab/calibration.hpp"
#include "lab/camera_enhance.hpp"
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
#if defined(LAB_ENABLE_YOLO)
#include "lab/yolo.hpp"
#endif

namespace fs = std::filesystem;
using nlohmann::ordered_json;
using namespace lab;

namespace {

std::vector<std::string> checkCalibration(const nlohmann::json& course,
                                          const Params& params) {
  std::vector<std::string> issues;
  const auto camera = course.value("camera", nlohmann::json::object());
  const auto vehicle = course.value("vehicle", nlohmann::json::object());
  const auto compare = [&](const nlohmann::json& section, const char* key,
                           double expected, const char* label) {
    if (std::abs(section.value(key, 0.0) - expected) <= params.sim.cal_tolerance)
      return;
    std::ostringstream message;
    message << label << ' ';
    if (section.contains(key)) message << section.at(key).dump();
    else message << "None";
    message << " != " << nlohmann::json(expected).dump();
    issues.push_back(message.str());
  };
  if (!camera.empty()) {
    compare(camera, "mount_height_m", params.camera.mount_height_m, "camera mount");
    compare(camera, "pitch_deg", params.camera.pitch_deg, "camera pitch");
    compare(camera, "hfov_deg", params.camera.hfov_deg, "camera hfov");
    if (camera.value("width", 0) != params.camera.width ||
        camera.value("height", 0) != params.camera.height)
      issues.emplace_back("camera resolution differs from the built world");
  }
  if (!vehicle.empty()) {
    compare(vehicle, "track_width_m", params.vehicle.track_width_m, "track width");
  }
  return issues;
}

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

#if defined(LAB_ENABLE_YOLO)
// Python loads .pt weights; the C++ port runs the exported ONNX graph.
// Resolve in order: the --model path itself if it is .onnx, then a sibling
// .onnx next to a .pt path, then cpp/models/line_yolov8n_seg.onnx.
// Returns an empty path when nothing exists (caller reports an error).
fs::path resolveOnnxModel(const fs::path& requested, const fs::path& root) {
  if (!requested.empty() && requested.extension() == ".onnx" &&
      fs::is_regular_file(requested)) {
    return requested;
  }
  if (!requested.empty() && requested.extension() == ".pt") {
    fs::path sibling = requested;
    sibling.replace_extension(".onnx");
    if (fs::is_regular_file(sibling)) return sibling;
  }
  const fs::path bundled = root / "cpp" / "models" / "line_yolov8n_seg.onnx";
  if (fs::is_regular_file(bundled)) return bundled;
  return {};
}

std::string fileHash16(const fs::path& path) {
  lab::Sha256 digest;
  std::ifstream in(path, std::ios::binary);
  if (!in) return {};
  std::vector<char> buffer(1 << 16);
  while (in) {
    in.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
    const std::streamsize got = in.gcount();
    if (got > 0) digest.update(buffer.data(), static_cast<size_t>(got));
  }
  return digest.hex().substr(0, 16);
}
#endif

std::string sourceHash(const fs::path& root) {
  lab::Sha256 digest;
  const fs::path cpp = root / "cpp";
  std::vector<fs::path> paths{cpp / "CMakeLists.txt"};
  for (const char* directory : {"app", "src", "include", "cmake"}) {
    for (const auto& entry : fs::recursive_directory_iterator(cpp / directory)) {
      if (entry.is_regular_file()) paths.push_back(entry.path());
    }
  }
  std::sort(paths.begin(), paths.end());
  for (const auto& path : paths) {
    std::ifstream in(path, std::ios::binary);
    if (!in) continue;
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
  out["enhance"] = {{"enabled", p.enhance.enabled},
                     {"clip_limit", p.enhance.clip_limit},
                     {"tiles_x", p.enhance.tiles_x},
                     {"tiles_y", p.enhance.tiles_y},
                     {"unsharp_amount", p.enhance.unsharp_amount},
                     {"unsharp_sigma", p.enhance.unsharp_sigma},
                     {"unsharp_radius", p.enhance.unsharp_radius}};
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

std::vector<std::string> hudLines(const std::string& pipeline,
                                  const std::string& project,
                                  const std::string& world, const std::string& image_processing,
                                  const CameraMeta& meta, double confidence,
                                  double error, double progress, const std::string& status,
                                  const PerceptionResult* result,
                                  const EnhanceStats& enhance_stats,
                                  double vision_ms, double frame_ms,
                                  const ControlResult* command = nullptr,
                                  const ControlParams* tuning = nullptr) {
  std::ostringstream camera;
  camera << "camera: mount " << meta.mount[0] << " " << meta.mount[1] << " "
         << meta.mount[2] << " p/r/y " << std::fixed << std::setprecision(1)
         << meta.pitch_deg << "/" << meta.roll_deg << "/" << meta.yaw_deg;
  std::ostringstream tracking;
  tracking << "conf " << std::fixed << std::setprecision(3) << confidence
           << " err " << std::setprecision(1) << error * 1000.0
           << " mm progress " << progress << " m";
  if (result && result->detection) {
    tracking << " · det " << std::setprecision(3) << result->detection->det_conf
             << " · mask " << result->detection->mask_px << " px"
             << " · infer " << std::setprecision(1) << result->detection->infer_ms
             << " ms";
  }
  tracking << " · enh " << std::setprecision(1) << enhance_stats.enhance_ms
           << " ms · clahe d " << enhance_stats.clahe_delta
           << " · sharp " << std::setprecision(2) << enhance_stats.sharpness
           << " · vision " << std::setprecision(1) << vision_ms
           << " ms · frame " << frame_ms << " ms";
  std::ostringstream motion;
  if (command) {
    motion << std::fixed << std::setprecision(2) << "target " << command->speed_mps
           << " m/s · yaw " << command->omega << " rad/s · wheels L "
           << std::setprecision(1) << command->left_motor_rad_s << " / R "
           << command->right_motor_rad_s << " rad/s";
  } else {
    motion << "Waiting for camera and control data";
  }
  std::vector<std::string> lines{
      "Autonomous Car Vision Lab", "project: " + project, "world: " + world,
      pipeline, "image: " + image_processing, camera.str(), tracking.str(),
      motion.str(), "status: " + status};
  if (tuning) {
    std::ostringstream settings;
    settings << std::fixed << std::setprecision(2)
             << "Tuning: speed cap " << tuning->speed_max_mps
             << " m/s · look-ahead limit " << tuning->lookahead_max_m << " m";
    lines.push_back(settings.str());
    lines.push_back("Focus Webots 3D view · U/J speed · I/K look-ahead · R reset · T save report");
  }
  return lines;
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

  std::ifstream course_file(args.path_json);
  nlohmann::json course_json;
  course_file >> course_json;
  const Course course = Course::fromJson(course_json);
  const bool loop = course_json.value("loop", false);
  int checkpoint = 1;
  if (loop) params.control.wheel_speed_limit_mps = 0.90;
  const char* stop_file = std::getenv("LAB_STOP");
  const char* speed_file = std::getenv("LAB_SPEED");
  const bool live_tuning = !std::getenv("LAB_SCORED") && course_json.value("live_tuning", false);
  const auto arena = course_json.value("arena_size_m", std::vector<double>{});
  const double limit_x = arena.size() == 2 ? arena[0] / 2 + 0.2 : params.sim.arena_limit_x;
  const double limit_z = arena.size() == 2 ? arena[1] / 2 + 0.2 : params.sim.arena_limit_z;
  const ControlParams initial_control = params.control;
  std::set<int> held_keys;
  ordered_json tuning_events = ordered_json::array();
  if (live_tuning) {
    api.enableKeyboard();
    std::cout << "[tuning] Focus the Webots 3D view. U/J speed, I/K look-ahead, R reset, T save report.\n";
  }
  const auto calibration_issues = checkCalibration(course_json, params);
  if (!calibration_issues.empty()) {
    std::cerr << "[line_follower] CALIBRATION MISMATCH: "
              << nlohmann::json(calibration_issues).dump() << '\n';
  }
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

  std::string model_path_str;
  std::string model_hash;
  std::string detector_device;
  double warm_up_ms_value = 0.0;
  ordered_json detector_info = ordered_json::object();
#if defined(LAB_ENABLE_YOLO)
  std::unique_ptr<Yolo> detector;
#endif
  const bool detector_requested = args.detector == "yolo";
  if (detector_requested) {
#if defined(LAB_ENABLE_YOLO)
    const fs::path onnx = resolveOnnxModel(args.model, root);
    if (onnx.empty()) {
      std::cerr << "[yolo] --detector yolo requested but no ONNX model found near "
                << args.model.string() << "\n";
      return 1;
    }
    std::shared_ptr<YoloBackend> backend = makeOnnxRuntimeBackend();
    if (!backend) backend = makeOpenCvDnnBackend();
    detector = std::make_unique<Yolo>(onnx.string(), params.yolo.imgsz, params.yolo.conf,
                                      params.yolo.class_line, backend);
    if (!detector->valid()) {
      std::cerr << "[yolo] " << detector->error() << "\n";
      return 1;
    }
    std::vector<uint8_t> black(static_cast<size_t>(params.camera.width) *
                               params.camera.height * 3,
                               0);
    warm_up_ms_value = detector->warm_up(black.data(), params.camera.width,
                                         params.camera.height);
    model_path_str = onnx.string();
    model_hash = fileHash16(onnx);
    detector_device = backend->name();
    detector_info["device"] = detector_device;
    detector_info["weights"] = model_path_str;
    detector_info["model_hash"] = model_hash;
    std::error_code size_ec;
    const auto bytes = fs::file_size(onnx, size_ec);
    detector_info["model_mb"] =
        pyRound(size_ec ? 0.0 : static_cast<double>(bytes) / 1e6, 2);
    detector_info["warm_up_ms"] = pyRound(warm_up_ms_value, 2);
    std::cout << "[yolo] backend " << detector_device << " · weights " << model_hash
              << " · warm-up " << pyRound(warm_up_ms_value, 2) << " ms\n";
#else
    std::cerr << "[yolo] this build was compiled without LAB_BUILD_YOLO=ON; "
                 "rebuild with -DLAB_BUILD_YOLO=ON\n";
    return 1;
#endif
  }

  const std::string algorithm = detector_requested ? "YOLO segmentation" : "Classical EM";
  const std::string detector_runtime = detector_requested ? "ONNX Runtime" : "Eigen/C++";
  std::string image_processing = "disabled";
  if (params.enhance.enabled) {
    image_processing = "C++ CLAHE";
    if (params.enhance.unsharp_amount > 0 && params.enhance.unsharp_sigma > 0 &&
        params.enhance.unsharp_radius > 0) {
      image_processing += " + C++ Unsharp";
    }
  }
  const std::string pipeline = "C++ · " + algorithm + " · " + detector_runtime;
  std::cout << "[program] controller: " << pipeline << "\n"
            << "[program] image: " << image_processing << "\n";

  ordered_json logger_meta;
  logger_meta["controller"] = "line_follower_cpp";
  logger_meta["implementation"] = "C++";
  logger_meta["algorithm"] = algorithm;
  logger_meta["detector_runtime"] = detector_runtime;
  logger_meta["image_processing"] = image_processing;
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
  logger_meta["detector_info"] = detector_info;
  logger_meta["device"] = detector_requested
                              ? ordered_json(detector_device)
                              : ordered_json(nullptr);
  logger_meta["memory_baseline_mb"] = nullptr;
  logger_meta["memory_after_model_mb"] = nullptr;
  logger_meta["memory_end_mb"] = nullptr;
  logger_meta["model"] = detector_requested ? ordered_json(model_path_str)
                                             : ordered_json(nullptr);
  logger_meta["model_hash"] = detector_requested ? ordered_json(model_hash)
                                                 : ordered_json(nullptr);
  logger_meta["warm_up_ms"] = detector_requested
                                  ? ordered_json(pyRound(warm_up_ms_value, 2))
                                  : ordered_json(nullptr);
  logger_meta["params"] = paramsJson(params);
  logger_meta["detector"] = args.detector;
  logger_meta["timestep_ms"] = api.basicTimeStep();
  logger_meta["devices"] = {"front_camera", "left_motor", "right_motor"};
  logger_meta["course_length_m"] = course.length();
  logger_meta["calibration_issues"] = calibration_issues;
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
  hud.show(hudLines(pipeline, root.filename().string(), world_name, image_processing,
                    meta, 0.0, 0.0, 0.0, status, nullptr, EnhanceStats{}, 0.0, 0.0,
                    nullptr, live_tuning ? &params.control : nullptr),
           guard_reset);
  std::string stop_reason = "max-steps";
  int exit_code = EXIT_SUCCESS;

  int step = 0;
  int passes = 0;
  int excursions = 0;
  double integral = 0.0;
  double progress_total = 0.0;
  std::vector<double> last_position = start_xyz;
  double last_time = api.time();
  bool captured = false;
  const auto started = std::chrono::steady_clock::now();
#ifdef __linux__
  auto sampled_at = started;
  const auto cpu_origin = std::clock();
  auto cpu_start = cpu_origin;
  std::optional<double> cpu_percent, rss_mb;
  const long page_size = sysconf(_SC_PAGESIZE);
#endif

  try {
    while (true) {
      const auto frame_started = std::chrono::steady_clock::now();
      if (api.step(api.basicTimeStep()) == -1) {
        stop_reason = "simulation ended";
        break;
      }
      if (stop_file && (passes >= 3 || fs::exists(stop_file))) {
        stop_reason = passes >= 3 ? "completed" : "dashboard stopped";
        break;
      }
      if (args.max_steps && step >= args.max_steps) {
        stop_reason = "max-steps reached";
        break;
      }
      if (live_tuning) {
        std::set<int> pressed;
        for (int key = api.keyboardKey(); key != -1; key = api.keyboardKey()) {
          pressed.insert(key);
        }
        const auto fresh = [&](int key) {
          return pressed.count(key) != 0 && held_keys.count(key) == 0;
        };
        if (fresh('T')) {
          stop_reason = "keyboard-finish";
          break;
        }
        auto& control = params.control;
        const double before_speed = control.speed_max_mps;
        const double before_lookahead = control.lookahead_max_m;
        if (speed_file && step % 5 == 0) {
          auto apply = [&](const char* name, double& setting, double low, double high) {
            const auto path = fs::path(speed_file).parent_path() / name;
            if (!fs::exists(path)) return;
            const auto pending = path.string() + ".reading";
            fs::rename(path, pending);
            double value;
            if (std::ifstream(pending) >> value) setting = std::clamp(value, low, high);
            fs::remove(pending);
          };
          apply("speed", control.speed_max_mps, 0.14, 0.90);
          apply("lookahead", control.lookahead_max_m, 0.20, 0.72);
        }
        if (fresh('R')) {
          control = initial_control;
        } else {
          const int speed_delta = fresh('U') - fresh('J');
          const int lookahead_delta = fresh('I') - fresh('K');
          if (speed_delta) {
            control.speed_max_mps = std::clamp(
                before_speed + 0.05 * speed_delta, control.speed_min_mps,
                std::max({control.speed_min_mps, control.wheel_speed_limit_mps,
                          initial_control.speed_max_mps}));
          }
          if (lookahead_delta) {
            control.lookahead_max_m = std::clamp(
                before_lookahead + 0.05 * lookahead_delta, control.lookahead_min_m,
                std::max({control.lookahead_min_m, params.birdseye.forward_max_m,
                          initial_control.lookahead_max_m}));
          }
        }
        held_keys = std::move(pressed);
        if (before_speed != control.speed_max_mps || before_lookahead != control.lookahead_max_m) {
          tuning_events.push_back({
              {"step", step}, {"sim_time_s", api.time()},
              {"speed_max_mps", pyRound(control.speed_max_mps, 4)},
              {"lookahead_max_m", pyRound(control.lookahead_max_m, 4)}});
        }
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
      // Enhancement inside the vision timing: the enhanced frame feeds both
      // perception and (when enabled) the viewer, mirroring Python.
      const EnhanceStats enhance_stats =
          enhanceFrame(frame, width, height, params.enhance);
      PerceptionResult result;
#if defined(LAB_ENABLE_YOLO)
      if (detector) {
        result = perceiveYolo(frame.data(), width, height, *detector, bev, prior,
                              params.fit);
      } else
#endif
      {
        result = perceive(frame.data(), bev, prior, params.segmentation, params.fit);
      }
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
      const double fraction = truth.s / course.length();
      if (loop && checkpoint < 4 && fraction >= checkpoint / 4.0 && fraction < checkpoint / 4.0 + 0.05)
        ++checkpoint;
      else if (loop && checkpoint == 4 && fraction < 0.05) {
        ++passes;
        checkpoint = 1;
      }
      const double local_s = loop && checkpoint == 1 && fraction > 0.95 ? 0 : truth.s;
      const double progress_s = local_s + passes * course.length();

      const bool finished = truth.s >= course.length() - params.sim.finish_margin_m;
      const bool strayed = std::abs(x) > limit_x || std::abs(z) > limit_z;
      if (!loop && (finished || strayed) && !args.no_reset) {
        passes += finished ? 1 : 0;
        excursions += strayed && !finished ? 1 : 0;
        teleportToStart(api, self, start_xyz, course.startYaw());
        api.setMotorVelocity(0.0, 0.0);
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
      if (result.detection) {
        row.det_conf = pyRound(result.detection->det_conf, 4);
        row.mask_px = result.detection->mask_px;
        row.infer_ms = pyRound(result.detection->infer_ms, 3);
      }
      row.coverage = pyRound(result.fit.coverage, 4);
      row.enhance_ms = pyRound(enhance_stats.enhance_ms, 3);
      row.clahe_delta = pyRound(enhance_stats.clahe_delta, 4);
      row.sharpness = pyRound(enhance_stats.sharpness, 4);
      row.v_true = v_true ? std::optional<double>(pyRound(*v_true, 4))
                          : std::nullopt;
#ifdef __linux__
      const auto sample_time = std::chrono::steady_clock::now();
      const double elapsed = std::chrono::duration<double>(sample_time - sampled_at).count();
      if (elapsed >= 0.5) {
        const auto cpu = std::clock();
        cpu_percent = pyRound(100.0 * (cpu - cpu_start) / CLOCKS_PER_SEC / elapsed, 1);
        cpu_start = cpu;
        sampled_at = sample_time;
      }
      if (!rss_mb || elapsed >= 0.5) {
        long total, resident;
        if (page_size > 0 && std::ifstream("/proc/self/statm") >> total >> resident)
          rss_mb = pyRound(resident * page_size / 1e6, 2);
      }
      row.cpu_s = double(std::clock() - cpu_origin) / CLOCKS_PER_SEC;
      row.cap = params.control.speed_max_mps;
      row.lookahead_limit = params.control.lookahead_max_m;
      row.lookahead_m = command.lookahead_m;
      row.cpu_percent = cpu_percent;
      row.rss_mb = rss_mb;
#endif
      logger.step(row);

      if (hud.enabled() && step % std::max(1, params.hud.every) == 0) {
        auto lines = hudLines(pipeline, root.filename().string(), world_name, image_processing, meta,
                          result.fit.confidence, result.fit.c, progress_s, status,
                          &result, enhance_stats, vision_ms, frame_ms, &command,
                          live_tuning ? &params.control : nullptr);
#ifdef __linux__
        std::ostringstream usage;
        usage << std::fixed << std::setprecision(1) << "C++ | CPU ";
        if (cpu_percent) usage << *cpu_percent;
        else usage << "--";
        usage << "% | RSS ";
        if (rss_mb) usage << *rss_mb;
        else usage << "--";
        lines.insert(lines.begin() + 1, usage.str() + " MB");
#endif
        if (loop) lines.push_back("Lap " + std::to_string(std::min(3, passes+1)) + "/3");
        hud.show(lines, status != "driving");
      }
      if (params.sim.status_every && step % params.sim.status_every == 0) {
        std::cout << "[status] step " << step << " conf " << result.fit.confidence
                  << " err " << result.fit.c * 1000.0 << " mm progress "
                  << progress_s << " m laps " << passes << "\n";
      }
      ++step;
    }
  } catch (const std::exception& exc) {
    exit_code = EXIT_FAILURE;
    stop_reason = std::string("exception: ") + exc.what();
    std::cerr << "[line_follower] fatal: " << exc.what() << "\n";
  }

  api.setMotorVelocity(0.0, 0.0);
  hud.clear();
  const double wall_s = std::chrono::duration<double>(
      std::chrono::steady_clock::now() - started).count();
  ordered_json final_meta;
  final_meta["steps"] = logger.steps();
  final_meta["wall_time_s"] = pyRound(wall_s, 2);
  if (live_tuning) final_meta["live_tuning_events"] = tuning_events;
  logger.finish(final_meta, {
      {"stop reason", stop_reason},
      {"passes", passes},
      {"arena excursions", excursions},
      {"calibration issues", calibration_issues.empty()
                                 ? ordered_json("none")
                                 : ordered_json(calibration_issues)},
      {"wall clock", std::to_string(static_cast<int>(std::nearbyint(wall_s))) + " s"},
  });
  writeReport(logger.dir(), params.report);
  std::cout << "[line_follower] summary: " << logger.dir().string() << "\n";
  if (stop_file && stop_reason != "simulation ended") api.quit(exit_code);
  return exit_code;
}
