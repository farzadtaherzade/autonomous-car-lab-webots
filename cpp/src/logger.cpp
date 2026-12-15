#include "lab/logger.hpp"

#include <chrono>
#include <cmath>
#include <ctime>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace lab {
namespace {

template <typename T>
nlohmann::ordered_json optionalJson(const std::optional<T>& value) {
  return value ? nlohmann::ordered_json(*value) : nlohmann::ordered_json(nullptr);
}

std::string utcStamp() {
  const auto now = std::chrono::system_clock::now();
  const std::time_t time = std::chrono::system_clock::to_time_t(now);
  std::tm tm{};
#ifdef _WIN32
  gmtime_s(&tm, &time);
#else
  gmtime_r(&time, &tm);
#endif
  std::ostringstream out;
  out << std::put_time(&tm, "%Y%m%dT%H%M%SZ");
  return out.str();
}

}  // namespace

RunLogger::RunLogger(const std::filesystem::path& root,
                     nlohmann::ordered_json meta, const std::string& tag,
                     int flush_every)
    : meta_(std::move(meta)), flush_every_(flush_every) {
  const std::string name = tag.empty() ? utcStamp() : utcStamp() + "_" + tag;
  dir_ = root / name;
  std::filesystem::create_directories(dir_ / "frames");
  jsonl_.open(dir_ / "frames.jsonl", std::ios::out | std::ios::trunc);
  meta_["started_utc"] = utcStamp();
  meta_["artifacts"] = {"run.json", "frames.jsonl", "summary.md",
                        "report.md", "report.json"};
  std::ofstream(dir_ / "run.json") << meta_.dump(2) << "\n";
  std::ofstream(root / "latest.txt") << name;
}

void RunLogger::step(const FrameRow& row) {
  ++steps_;
  sum_conf_ += row.conf;
  sum_residual_ += row.residual_m;
  sum_lateral_ += std::abs(row.lat_err_true_m);
  nlohmann::ordered_json record;
  record["step"] = row.step;
  record["t"] = row.t;
  record["conf"] = row.conf;
  record["n_points"] = row.n_points;
  record["residual_m"] = row.residual_m;
  record["lat_err_fit_m"] = row.lat_err_fit_m;
  record["lat_err_true_m"] = row.lat_err_true_m;
  record["curvature"] = row.curvature;
  record["omega"] = row.omega;
  record["speed"] = row.speed;
  record["v_left"] = row.v_left;
  record["v_right"] = row.v_right;
  record["vision_ms"] = row.vision_ms;
  record["frame_ms"] = row.frame_ms;
  record["progress_m"] = row.progress_m;
  record["laps"] = row.laps;
  record["mu_dark"] = row.mu_dark;
  record["mu_light"] = row.mu_light;
  record["x"] = row.x;
  record["z"] = row.z;
  record["yaw"] = row.yaw;
  record["coverage"] = row.coverage;
  record["det_conf"] = optionalJson(row.det_conf);
  record["mask_px"] = optionalJson(row.mask_px);
  record["infer_ms"] = optionalJson(row.infer_ms);
  record["rss_mb"] = optionalJson(row.rss_mb);
  record["cpu_percent"] = optionalJson(row.cpu_percent);
  record["cpu_s"] = row.cpu_s;
  record["cap"] = row.cap;
  record["lookahead_limit"] = row.lookahead_limit;
  record["lookahead_m"] = row.lookahead_m;
  record["v_true"] = optionalJson(row.v_true);
  record["enhance_ms"] = row.enhance_ms;
  record["clahe_delta"] = row.clahe_delta;
  record["sharpness"] = row.sharpness;
  jsonl_ << record.dump() << "\n";
  if (steps_ % flush_every_ == 0) jsonl_.flush();
}

void RunLogger::finish(const nlohmann::ordered_json& final_meta,
                       const nlohmann::ordered_json& extra) {
  jsonl_.flush();
  jsonl_.close();
  for (auto it = final_meta.begin(); it != final_meta.end(); ++it) {
    meta_[it.key()] = it.value();
  }
  std::ofstream(dir_ / "run.json") << meta_.dump(2) << "\n";

  const double mean_conf = steps_ ? sum_conf_ / steps_ : 0.0;
  const double mean_resid = steps_ ? sum_residual_ / steps_ : 0.0;
  const double mean_lateral = steps_ ? sum_lateral_ / steps_ : 0.0;
  std::ostringstream summary;
  summary << "# Run summary\n\n"
          << "- steps: " << steps_ << "\n"
          << "- mean confidence: " << std::fixed << std::setprecision(4)
          << mean_conf << "\n"
          << "- mean residual (m): " << mean_resid << "\n"
          << "- mean |true lateral error| (m): " << mean_lateral << "\n\n"
          << "## Run notes\n\n";
  for (auto it = extra.begin(); it != extra.end(); ++it) {
    summary << "- " << it.key() << ": "
              << (it.value().is_string() ? it.value().get<std::string>()
                                          : it.value().dump())
              << "\n";
  }
  std::ofstream(dir_ / "summary.md") << summary.str();
}

}  // namespace lab
