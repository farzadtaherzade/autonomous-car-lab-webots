#pragma once
#include <filesystem>
#include <string>
#include <vector>

#include "lab/config.hpp"

namespace lab {

struct CameraParams {
  std::vector<double> translation{0.15, 0.10, 0.0};
  double pitch_deg{40.0};
  double hfov_deg{80.0};
  int width{640};
  int height{480};
  double mount_height_m{0.185};
};

struct EnhanceParams {
  bool enabled{true};
  double clip_limit{2.0};
  int tiles_x{8};
  int tiles_y{6};
  double unsharp_amount{0.6};
  double unsharp_sigma{1.0};
  int unsharp_radius{3};
};

struct VehicleParams {
  double track_width_m{0.32};
  double wheel_radius_m{0.05};
  double motor_sign{1.0};
};

struct BirdseyeParams {
  double forward_min_m{0.22};
  double forward_max_m{0.72};
  double lateral_half_m{0.30};
  double resolution_m{0.005};
};

struct SegmentationParams {
  int components{3};
  int em_iterations{12};
  std::vector<double> init_percentiles{5.0, 50.0, 95.0};
  double min_sigma{0.02};
  double far_row_prior{0.55};
};

struct FitParams {
  int row_stride{3};
  int irls_iterations{4};
  double huber_scale_m{0.05};
  double mass_half{4.0};
  double coverage_full{0.50};
  double residual_tolerance_m{0.02};
};

struct ControlParams {
  double speed_max_mps{0.50};
  double speed_min_mps{0.14};
  double confidence_mid{0.35};
  double confidence_slope{9.0};
  double lookahead_base_m{0.22};
  double lookahead_per_mps{0.45};
  double lookahead_min_m{0.20};
  double lookahead_max_m{0.42};
  double error_distance_m{0.25};
  double lateral_kp{6.0};
  double lateral_ki{1.2};
  double integral_limit{0.30};
  double yaw_rate_limit{2.0};
  double wheel_speed_limit_mps{0.62};
};

struct YoloParams {
  int imgsz{320};
  double conf{0.25};
  std::string device{"cuda"};
  int capture_poses{40};
  int class_line{0};  // DATA_CLASS_LINE
};

struct LoggingParams {
  std::string root{"logs"};
  int flush_every{25};
  int debug_frame_every{40};
};

struct HudParams {
  bool enabled{true};
  int every{10};
  double x{0.01};
  double y{0.02};
  double line_spacing{0.032};
  double size{0.045};
  int color{15268095};
  int warning_color{16728128};
  double transparency{0.15};
  std::string font{"Arial"};
};

struct SimParams {
  double start_height_m{0.085};
  double finish_margin_m{0.25};
  double arena_limit_x{4.2};
  double arena_limit_z{3.2};
  int capture_seed{7};
  double capture_lateral_m{0.15};
  double capture_yaw_deg{3.0};
  int capture_settle_steps{5};
  std::string detector_default{"classical"};
  int max_steps_default{0};
  int capture_at_step{20};
  double cal_tolerance{0.001};
  double start_tol_m{0.05};
  double start_y_tol_m{0.05};
  double start_tol_deg{3.0};
  double start_tilt_deg{10.0};
  int status_every{200};
};

struct ReportParams {
  bool tracemalloc{false};
  double percentile{95.0};
  int segments{8};
  double detection_cut{0.25};
  double yaw_saturation{1.99};
};

struct Paths {
  std::filesystem::path world;
  std::filesystem::path path_json;
  std::filesystem::path weights;
  std::filesystem::path log_root;
};

struct Params {
  CameraParams camera;
  EnhanceParams enhance;
  VehicleParams vehicle;
  BirdseyeParams birdseye;
  SegmentationParams segmentation;
  FitParams fit;
  ControlParams control;
  YoloParams yolo;
  LoggingParams logging;
  HudParams hud;
  SimParams sim;
  ReportParams report;
  Paths paths;

  static Params load(const Config& config);
};

}  // namespace lab
