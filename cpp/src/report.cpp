#include "lab/report.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <numeric>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace lab {
namespace {

using Json = nlohmann::ordered_json;
using Column = std::vector<std::optional<double>>;
using Records = std::map<std::string, Column>;

template <typename T>
Json nullable(const std::optional<T>& value) {
  return value ? Json(*value) : Json(nullptr);
}

double roundTo(double value, int digits) {
  if (!std::isfinite(value)) return value;
  const double scale = std::pow(10.0, digits);
  return std::nearbyint(value * scale) / scale;
}

Json jsonOrNull(const Json& meta, const char* key) {
  auto it = meta.find(key);
  if (it == meta.end() || it->is_null()) return Json(nullptr);
  return *it;
}

std::optional<double> numeric(const Json& value) {
  if (!value.is_number()) return std::nullopt;
  const double out = value.get<double>();
  if (!std::isfinite(out)) return std::nullopt;
  return out;
}

void readFrames(const std::filesystem::path& path, Records& records) {
  std::ifstream in(path);
  if (!in) return;
  std::string line;
  while (std::getline(in, line)) {
    if (line.find_first_not_of(" \t\r\n") == std::string::npos) continue;
    try {
      const Json record = Json::parse(line);
      if (!record.is_object()) continue;
      for (auto it = record.begin(); it != record.end(); ++it) {
        records[it.key()].push_back(numeric(it.value()));
      }
      // Keep columns aligned when a record omits a field.
      const size_t last = records.begin()->second.size();
      for (auto& [key, column] : records) {
        if (column.size() < last) column.resize(last, std::nullopt);
      }
    } catch (const std::exception&) {
      // Skip truncated final lines, matching Python's JSONDecodeError path.
    }
  }
}

std::vector<double> values(const Records& records, const std::string& key) {
  std::vector<double> out;
  auto it = records.find(key);
  if (it == records.end()) return out;
  out.reserve(it->second.size());
  for (const auto& value : it->second) {
    if (value && std::isfinite(*value)) out.push_back(*value);
  }
  return out;
}

double percentileLinear(std::vector<double> values_in, double q) {
  if (values_in.empty()) return 0.0;
  std::sort(values_in.begin(), values_in.end());
  const double h = (static_cast<double>(values_in.size()) - 1.0) * q / 100.0;
  const int lo = static_cast<int>(std::floor(h));
  const int hi = static_cast<int>(std::ceil(h));
  const double frac = h - lo;
  return values_in[lo] * (1.0 - frac) + values_in[hi] * frac;
}

std::optional<Json> stats(const std::vector<double>& input, double scale,
                          const ReportParams& cfg) {
  if (input.empty()) return std::nullopt;
  std::vector<double> scaled(input);
  for (double& value : scaled) value *= scale;
  double mean = 0.0;
  for (double value : scaled) mean += value;
  mean /= static_cast<double>(scaled.size());
  Json out;
  out["n"] = static_cast<int>(scaled.size());
  out["mean"] = roundTo(mean, 4);
  out["median"] = roundTo(percentileLinear(scaled, 50.0), 4);
  out["p05"] = roundTo(percentileLinear(scaled, 100.0 - cfg.percentile), 4);
  out["p95"] = roundTo(percentileLinear(scaled, cfg.percentile), 4);
  out["max"] = roundTo(*std::max_element(scaled.begin(), scaled.end()), 4);
  return out;
}

std::string fmtStat(const std::optional<Json>& value, const std::string& unit) {
  if (!value) return "not recorded";
  std::ostringstream out;
  out << "mean " << std::fixed << std::setprecision(3)
      << (*value)["mean"].get<double>() << unit << " · median "
      << (*value)["median"].get<double>() << unit << " · p95 "
      << (*value)["p95"].get<double>() << unit << " · max "
      << (*value)["max"].get<double>() << unit << " (n="
      << (*value)["n"].get<int>() << ")";
  return out.str();
}

std::string fmtValue(const Json& value, const std::string& fallback = "not recorded") {
  if (value.is_null()) return fallback;
  if (value.is_string()) return value.get<std::string>();
  return value.dump();
}

Json readMeta(const std::filesystem::path& run_dir) {
  std::ifstream in(run_dir / "run.json");
  if (!in) return Json::object();
  try {
    Json meta;
    in >> meta;
    return meta;
  } catch (const std::exception&) {
    return Json::object();
  }
}

std::map<std::string, std::string> readNotes(const std::filesystem::path& run_dir) {
  std::map<std::string, std::string> notes;
  std::ifstream in(run_dir / "summary.md");
  if (!in) return notes;
  std::string line;
  bool inside = false;
  while (std::getline(in, line)) {
    if (line.rfind("## Run notes", 0) == 0) {
      inside = true;
      continue;
    }
    if (inside && line.rfind("## ", 0) == 0) break;
    if (!inside || line.rfind("- ", 0) != 0) continue;
    const std::string body = line.substr(2);
    const size_t split = body.find(": ");
    if (split == std::string::npos) continue;
    notes[body.substr(0, split)] = body.substr(split + 2);
  }
  return notes;
}

Json noteText(const std::map<std::string, std::string>& notes, const char* key) {
  // Python keeps the raw summary.md strings ("0", "max-steps reached").
  auto it = notes.find(key);
  if (it == notes.end() || it->second == "None" || it->second == "not recorded") {
    return Json(nullptr);
  }
  return Json(it->second);
}

Json breakdown(const Records& records, const std::optional<double>& course_length,
               const ReportParams& cfg) {
  const auto progress = values(records, "progress_m");
  if (progress.empty()) return Json::object();
  const double length = course_length && *course_length > 0.0
      ? *course_length : *std::max_element(progress.begin(), progress.end());
  if (length <= 0.0) return Json::object();
  const auto laps_col = records.find("laps");
  const auto lat_col = records.find("lat_err_true_m");
  const auto speed_col = records.find("speed");
  const auto det_col = records.find("det_conf");

  Json out;
  for (const char* part : {"pass", "segment"}) {
    std::map<int, std::vector<size_t>> buckets;
    for (size_t i = 0; i < progress.size(); ++i) {
      int key = 0;
      if (std::string(part) == "pass") {
        if (laps_col != records.end() && i < laps_col->second.size() &&
            laps_col->second[i]) {
          key = static_cast<int>(*laps_col->second[i]);
        }
      } else {
        const int segments = std::max(1, cfg.segments);
        key = std::min(segments - 1,
                       static_cast<int>(std::fmod(progress[i], length) / length * segments));
      }
      buckets[key].push_back(i);
    }
    Json summary;
    for (const auto& [key, indices] : buckets) {
      std::vector<double> err, speed, det;
      for (size_t index : indices) {
        if (lat_col != records.end() && index < lat_col->second.size() &&
            lat_col->second[index]) {
          err.push_back(std::abs(*lat_col->second[index]));
        }
        if (speed_col != records.end() && index < speed_col->second.size() &&
            speed_col->second[index]) {
          speed.push_back(*speed_col->second[index]);
        }
        if (det_col != records.end() && index < det_col->second.size() &&
            det_col->second[index]) {
          det.push_back(*det_col->second[index]);
        }
      }
      Json item;
      item["steps"] = static_cast<int>(indices.size());
      item["rms_cross_track_mm"] = err.empty()
          ? Json(nullptr)
          : Json(roundTo(std::sqrt(std::accumulate(err.begin(), err.end(), 0.0,
                                                  [](double a, double b) {
                                                    return a + b * b;
                                                  }) / err.size()) * 1000.0, 2));
      item["mean_speed_mps"] = speed.empty()
          ? Json(nullptr)
          : Json(roundTo(std::accumulate(speed.begin(), speed.end(), 0.0) /
                         speed.size(), 4));
      if (det.empty()) {
        item["detection_rate"] = nullptr;
      } else {
        const double rate = static_cast<double>(std::count_if(
            det.begin(), det.end(), [&](double value) {
              return value > cfg.detection_cut;
            })) / det.size();
        item["detection_rate"] = roundTo(rate, 4);
      }
      summary[std::to_string(key)] = item;
    }
    out[part] = summary;
  }
  return out;
}

std::string render(const Json& metrics) {
  const Json& run = metrics["run"];
  const Json& speed = metrics["speed"];
  const Json& mem = metrics["memory"];
  const Json& det = metrics["detection"];
  const Json& track = metrics["tracking"];
  const Json& steer = metrics["steering"];

  std::string rate = "not recorded";
  if (!det["detection_rate"].is_null()) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(1)
        << det["detection_rate"].get<double>() * 100.0 << " %";
    rate = out.str();
  }
  std::string saturation = "not recorded";
  if (!steer["yaw_saturation_share"].is_null()) {
    std::ostringstream out;
    out << std::fixed << std::setprecision(1)
        << steer["yaw_saturation_share"].get<double>() * 100.0 << " %";
    saturation = out.str();
  }

  std::ostringstream out;
  out << "# Run report - " << run["directory"].get<std::string>() << "\n\n";
  out << "## Run\n\n";
  out << "- steps: " << run["steps"].dump() << " · sim time: "
      << fmtValue(run["sim_time_s"]) << " s\n";
  out << "- implementation: " << fmtValue(run["implementation"])
      << " · controller: " << fmtValue(run["controller"]) << "\n";
  out << "- detector: `" << fmtValue(run["detector"], "classical")
      << "` · source hash: `" << fmtValue(run["source_hash"]) << "`\n";
  out << "- algorithm: " << fmtValue(run["algorithm"])
      << " · runtime: " << fmtValue(run["detector_runtime"]) << "\n"
      << "- image processing: " << fmtValue(run["image_processing"]) << "\n";
  out << "- stop reason: " << fmtValue(run["stop_reason"]) << " · passes: "
      << fmtValue(run["passes"]) << " · excursions: "
      << fmtValue(run["arena_excursions"]) << "\n\n";

  out << "## Speed\n\n";
  out << "- measured (Supervisor pose delta): "
      << fmtStat(speed["measured_mps"].is_null()
                     ? std::nullopt : std::optional<Json>(speed["measured_mps"]), " m/s")
      << "\n";
  out << "- commanded: "
      << fmtStat(speed["commanded_mps"].is_null()
                     ? std::nullopt : std::optional<Json>(speed["commanded_mps"]), " m/s")
      << "\n";
  out << "- vision latency: "
      << fmtStat(speed["vision_ms"].is_null()
                     ? std::nullopt : std::optional<Json>(speed["vision_ms"]), " ms")
      << "\n";
  out << "- image enhancement latency: "
      << fmtStat(speed["enhancement_ms"].is_null()
                     ? std::nullopt : std::optional<Json>(speed["enhancement_ms"]), " ms")
      << "\n";
  out << "- control period: "
      << fmtStat(speed["control_period_ms"].is_null()
                     ? std::nullopt : std::optional<Json>(speed["control_period_ms"]), " ms")
      << " · control rate: " << fmtValue(speed["control_hz"]) << " Hz · vision rate: "
      << fmtValue(speed["vision_fps"]) << " fps\n\n";

  out << "## Memory\n\n";
  out << "- process RSS: "
      << fmtStat(mem["rss_mb"].is_null()
                     ? std::nullopt : std::optional<Json>(mem["rss_mb"]), " MB")
      << "\n";
  out << "- baseline before model load: " << fmtValue(mem["baseline_mb"]) << " MB\n";
  out << "- after model load: " << fmtValue(mem["after_model_mb"]) << " MB\n";
  out << "- GPU peak allocated: " << fmtValue(mem["gpu_peak_mb"]) << " MB\n";
  out << "- model: " << fmtValue(mem.value("model", Json(nullptr)))
      << " · device: " << fmtValue(mem.value("device", Json(nullptr)))
      << " · warm-up: " << fmtValue(mem.value("warm_up_ms", Json(nullptr))) << " ms\n\n";

  out << "## Detection\n\n";
  out << "- YOLO detection rate (> " << fmtValue(det["detection_cut"])
      << " confidence): " << rate << "\n";
  out << "- longest streak without a line: "
      << fmtValue(det["longest_lost_streak"]) << " frames\n";
  out << "- detection confidence: "
      << fmtStat(det["det_conf"].is_null()
                     ? std::nullopt : std::optional<Json>(det["det_conf"]), "") << "\n";
  out << "- mask pixels: "
      << fmtStat(det["mask_px"].is_null()
                     ? std::nullopt : std::optional<Json>(det["mask_px"]), " px")
      << "\n";
  out << "- inference latency: "
      << fmtStat(det["inference_ms"].is_null()
                     ? std::nullopt : std::optional<Json>(det["inference_ms"]), " ms")
      << "\n";
  out << "- fit confidence / coverage: "
      << fmtStat(det["confidence"].is_null()
                     ? std::nullopt : std::optional<Json>(det["confidence"]), "")
      << " / "
      << fmtStat(det["coverage"].is_null()
                     ? std::nullopt : std::optional<Json>(det["coverage"]), "")
      << "\n";
  out << "- fit residual: "
      << fmtStat(det["residual_mm"].is_null()
                     ? std::nullopt : std::optional<Json>(det["residual_mm"]), " mm")
      << "\n\n";

  out << "## Tracking (ground truth)\n\n";
  out << "- RMS cross-track error: " << fmtValue(track["rms_cross_track_mm"])
      << " mm\n";
  out << "- |cross-track|: "
      << fmtStat(track["cross_track_mm"].is_null()
                     ? std::nullopt : std::optional<Json>(track["cross_track_mm"]), " mm")
      << "\n";
  out << "- fit minus truth: "
      << fmtStat(track["fit_minus_true_mm"].is_null()
                     ? std::nullopt : std::optional<Json>(track["fit_minus_true_mm"]), " mm")
      << "\n";
  out << "- distance logged: " << fmtValue(track["distance_m"])
      << " m · passes: " << fmtValue(track["laps"]) << "\n\n";

  out << "## Steering\n\n";
  out << "- |yaw rate|: "
      << fmtStat(steer["abs_yaw_rate_rad_s"].is_null()
                     ? std::nullopt : std::optional<Json>(steer["abs_yaw_rate_rad_s"]),
                 " rad/s")
      << "\n";
  out << "- curvature: "
      << fmtStat(steer["curvature"].is_null()
                     ? std::nullopt : std::optional<Json>(steer["curvature"]), " 1/m")
      << "\n";
  out << "- share of steps at the yaw-rate limit: " << saturation << "\n\n";

  out << "## Segments\n\n";
  const Json& groups = metrics["breakdown"];
  bool any = false;
  if (groups.is_object()) {
    for (auto part = groups.begin(); part != groups.end(); ++part) {
      for (auto group = part.value().begin(); group != part.value().end(); ++group) {
        any = true;
        out << "- `" << part.key() << " " << group.key() << "`: "
            << (*group)["steps"].dump() << " steps · RMS "
            << fmtValue((*group)["rms_cross_track_mm"]) << " mm · speed "
            << fmtValue((*group)["mean_speed_mps"]) << " m/s · detection "
            << fmtValue((*group)["detection_rate"]) << "\n";
      }
    }
  }
  if (!any) out << "- no progress data recorded\n";
  out << "\n";
  if (metrics.contains("live_tuning_events")) {
    out << "## Live tuning\n\n";
    const auto& events = metrics["live_tuning_events"];
    if (events.empty()) {
      out << "The settings stayed at their starting values.\n\n";
    } else {
      out << "| Step | Sim time (s) | Speed cap (m/s) | Look-ahead limit (m) |\n"
          << "| ---: | ---: | ---: | ---: |\n";
      for (const auto& event : events) {
        out << "| " << event["step"].dump() << " | " << event["sim_time_s"].dump()
            << " | " << event["speed_max_mps"].dump()
            << " | " << event["lookahead_max_m"].dump() << " |\n";
      }
      out << "\n";
    }
  }
  return out.str();
}

}  // namespace

Json collectReport(const std::filesystem::path& run_dir, const ReportParams& cfg) {
  Records records;
  readFrames(run_dir / "frames.jsonl", records);
  const Json meta = readMeta(run_dir);
  const auto notes = readNotes(run_dir);

  const auto speed = values(records, "speed");
  const auto v_true = values(records, "v_true");
  const auto vision = values(records, "vision_ms");
  const auto period = values(records, "frame_ms");
  const auto rss = values(records, "rss_mb");
  const auto lat_true = values(records, "lat_err_true_m");
  const auto lat_fit = values(records, "lat_err_fit_m");
  const auto conf = values(records, "conf");
  const auto omega = values(records, "omega");
  const auto curvature = values(records, "curvature");
  const auto det_conf = values(records, "det_conf");
  const auto mask_px = values(records, "mask_px");
  const auto infer = values(records, "infer_ms");
  const auto coverage = values(records, "coverage");
  const auto residual = values(records, "residual_m");
  const auto progress = values(records, "progress_m");
  const auto laps = values(records, "laps");
  const auto times = values(records, "t");

  int longest_lost = 0;
  int streak = 0;
  for (double value : det_conf) {
    streak = value <= cfg.detection_cut ? streak + 1 : 0;
    longest_lost = std::max(longest_lost, streak);
  }

  std::vector<double> abs_lat(lat_true);
  for (double& value : abs_lat) value = std::abs(value);
  std::vector<double> fit_minus_true;
  fit_minus_true.reserve(std::min(lat_fit.size(), lat_true.size()));
  for (size_t i = 0; i < std::min(lat_fit.size(), lat_true.size()); ++i) {
    fit_minus_true.push_back((lat_fit[i] - lat_true[i]) * 1000.0);
  }
  std::vector<double> abs_omega(omega);
  for (double& value : abs_omega) value = std::abs(value);

  Json report;
  report["run"]["directory"] = run_dir.filename().string();
  report["run"]["steps"] = static_cast<int>(records["step"].size());
  report["run"]["sim_time_s"] = times.empty() ? Json(nullptr)
      : Json(roundTo(times.back(), 3));
  report["run"]["detector"] = jsonOrNull(meta, "detector");
  for (const char* key : {"controller", "implementation", "algorithm", "detector_runtime",
                         "image_processing", "world_name", "timestep_ms", "course_length_m"}) {
    report["run"][key] = jsonOrNull(meta, key);
  }
  report["run"]["stop_reason"] = noteText(notes, "stop reason");
  report["run"]["passes"] = noteText(notes, "passes");
  report["run"]["arena_excursions"] = noteText(notes, "arena excursions");
  report["run"]["source_hash"] = jsonOrNull(meta, "source_hash");

  report["speed"]["measured_mps"] = nullable(stats(v_true, 1.0, cfg));
  report["speed"]["commanded_mps"] = nullable(stats(speed, 1.0, cfg));
  report["speed"]["vision_ms"] = nullable(stats(vision, 1.0, cfg));
  report["speed"]["enhancement_ms"] =
      nullable(stats(values(records, "enhance_ms"), 1.0, cfg));
  report["speed"]["control_period_ms"] = nullable(stats(period, 1.0, cfg));
  double period_mean = 0.0;
  for (double value : period) period_mean += value;
  if (!period.empty()) period_mean /= period.size();
  report["speed"]["control_hz"] = period_mean > 0.0
      ? Json(roundTo(1000.0 / period_mean, 2)) : Json(nullptr);
  double vision_mean = 0.0;
  for (double value : vision) vision_mean += value;
  if (!vision.empty()) vision_mean /= vision.size();
  report["speed"]["vision_fps"] = vision_mean > 0.0
      ? Json(roundTo(1000.0 / vision_mean, 2)) : Json(nullptr);

  report["memory"]["rss_mb"] = nullable(stats(rss, 1.0, cfg));
  report["memory"]["baseline_mb"] = jsonOrNull(meta, "memory_baseline_mb");
  report["memory"]["after_model_mb"] = jsonOrNull(meta, "memory_after_model_mb");
  report["memory"]["gpu_peak_mb"] = jsonOrNull(meta, "gpu_peak_mb");
  for (const char* key : {"model", "device", "model_hash", "warm_up_ms"}) {
    report["memory"][key] = jsonOrNull(meta, key);
  }

  report["detection"]["detection_cut"] = cfg.detection_cut;
  report["detection"]["detection_rate"] = det_conf.empty() ? Json(nullptr)
      : Json(roundTo(static_cast<double>(std::count_if(
            det_conf.begin(), det_conf.end(), [&](double value) {
              return value > cfg.detection_cut;
            })) / det_conf.size(), 4));
  report["detection"]["det_conf"] = nullable(stats(det_conf, 1.0, cfg));
  report["detection"]["mask_px"] = nullable(stats(mask_px, 1.0, cfg));
  report["detection"]["inference_ms"] = nullable(stats(infer, 1.0, cfg));
  report["detection"]["confidence"] = nullable(stats(conf, 1.0, cfg));
  report["detection"]["coverage"] = nullable(stats(coverage, 1.0, cfg));
  report["detection"]["residual_mm"] = nullable(stats(residual, 1000.0, cfg));
  report["detection"]["longest_lost_streak"] = det_conf.empty()
      ? Json(nullptr) : Json(longest_lost);

  report["tracking"]["cross_track_mm"] = nullable(stats(abs_lat, 1000.0, cfg));
  double rms = 0.0;
  for (double value : lat_true) rms += value * value;
  report["tracking"]["rms_cross_track_mm"] = lat_true.empty() ? Json(nullptr)
      : Json(roundTo(std::sqrt(rms / lat_true.size()) * 1000.0, 3));
  report["tracking"]["fit_minus_true_mm"] =
      nullable(stats(fit_minus_true, 1.0, cfg));
  report["tracking"]["distance_m"] = progress.empty() ? Json(nullptr)
      : Json(roundTo(*std::max_element(progress.begin(), progress.end()), 3));
  report["tracking"]["laps"] = laps.empty() ? Json(nullptr)
      : Json(static_cast<int>(*std::max_element(laps.begin(), laps.end())));

  report["steering"]["abs_yaw_rate_rad_s"] =
      nullable(stats(abs_omega, 1.0, cfg));
  report["steering"]["curvature"] = nullable(stats(curvature, 1.0, cfg));
  report["steering"]["yaw_saturation_share"] = omega.empty() ? Json(nullptr)
      : Json(roundTo(static_cast<double>(std::count_if(
            omega.begin(), omega.end(), [&](double value) {
              return std::abs(value) >= cfg.yaw_saturation;
            })) / omega.size(), 4));

  std::optional<double> course_length;
  auto meta_course = meta.find("course_length_m");
  if (meta_course != meta.end()) course_length = numeric(*meta_course);
  report["breakdown"] = breakdown(records, course_length, cfg);
  if (meta.contains("live_tuning_events")) {
    report["live_tuning_events"] = meta["live_tuning_events"];
  }
  return report;
}

void writeReport(const std::filesystem::path& run_dir, const ReportParams& cfg) {
  const Json report = collectReport(run_dir, cfg);
  std::ofstream(run_dir / "report.json") << report.dump(2) << "\n";
  std::ofstream(run_dir / "report.md") << render(report);
}

}  // namespace lab
