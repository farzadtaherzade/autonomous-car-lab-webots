#pragma once
#include <filesystem>
#include <fstream>
#include <optional>
#include <string>

#include <nlohmann/json.hpp>

namespace lab {

struct FrameRow {
  int step{0};
  double t{0.0};
  double conf{0.0};
  int n_points{0};
  double residual_m{0.0};
  double lat_err_fit_m{0.0};
  double lat_err_true_m{0.0};
  double curvature{0.0};
  double omega{0.0};
  double speed{0.0};
  double v_left{0.0};
  double v_right{0.0};
  double vision_ms{0.0};
  double frame_ms{0.0};
  double progress_m{0.0};
  int laps{0};
  double mu_dark{0.0};
  double mu_light{0.0};
  double x{0.0};
  double z{0.0};
  double yaw{0.0};
  double coverage{0.0};
  std::optional<double> det_conf;
  std::optional<int> mask_px;
  std::optional<double> infer_ms;
  std::optional<double> rss_mb;
  std::optional<double> cpu_percent;
  double cpu_s{}, cap{}, lookahead_limit{}, lookahead_m{};
  std::optional<double> v_true;
  double enhance_ms{0.0};
  double clahe_delta{0.0};
  double sharpness{0.0};
};

class RunLogger {
 public:
  RunLogger(const std::filesystem::path& root, nlohmann::ordered_json meta,
            const std::string& tag, int flush_every);
  void step(const FrameRow& row);
  void finish(const nlohmann::ordered_json& final_meta,
              const nlohmann::ordered_json& extra);
  const std::filesystem::path& dir() const { return dir_; }
  int steps() const { return steps_; }

 private:
  std::filesystem::path dir_;
  std::ofstream jsonl_;
  nlohmann::ordered_json meta_;
  int steps_{0};
  int flush_every_{25};
  double sum_conf_{0.0};
  double sum_residual_{0.0};
  double sum_lateral_{0.0};
};

}  // namespace lab
