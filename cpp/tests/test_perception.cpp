#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <nlohmann/json.hpp>

#include "lab/math_constants.hpp"
#include "lab/params.hpp"
#include "lab/perception.hpp"

namespace fs = std::filesystem;
using nlohmann::ordered_json;

namespace {

std::vector<uint8_t> readBytes(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) throw std::runtime_error("missing fixture: " + path.string());
  return std::vector<uint8_t>(std::istreambuf_iterator<char>(in),
                              std::istreambuf_iterator<char>());
}

std::vector<double> readDoubles(const fs::path& path) {
  const auto bytes = readBytes(path);
  if (bytes.size() % sizeof(double) != 0) {
    throw std::runtime_error("bad double fixture: " + path.string());
  }
  std::vector<double> out(bytes.size() / sizeof(double));
  std::memcpy(out.data(), bytes.data(), bytes.size());
  return out;
}

double maxAbs(const std::vector<double>& a, const std::vector<double>& b) {
  if (a.size() != b.size()) return std::numeric_limits<double>::infinity();
  double out = 0.0;
  for (size_t i = 0; i < a.size(); ++i) {
    out = std::max(out, std::abs(a[i] - b[i]));
  }
  return out;
}

Eigen::Matrix3d defaultRotation(const lab::CameraParams& camera) {
  const double pitch = camera.pitch_deg * lab::kPi / 180.0;
  const double c = std::cos(pitch);
  const double s = std::sin(pitch);
  Eigen::Matrix3d rot;
  rot << 0.0, s, -c,
         0.0, c, s,
         1.0, 0.0, 0.0;
  return rot;
}

bool close(double value, double expected, double tolerance) {
  return std::abs(value - expected) <= tolerance;
}

}  // namespace

int main(int argc, char** argv) {
  const fs::path fixtures = argc > 1 ? fs::path(argv[1])
      : fs::path("cpp/tests/fixtures");
  try {
    ordered_json manifest;
    std::ifstream(fixtures / "manifest.json") >> manifest;
    const int width = manifest["image"]["width"].get<int>();
    const int height = manifest["image"]["height"].get<int>();
    const int grid_rows = manifest["grid"]["rows"].get<int>();
    const int grid_cols = manifest["grid"]["cols"].get<int>();

    lab::Params params;
    const Eigen::Matrix3d rot = defaultRotation(params.camera);
    const Eigen::Vector3d mount(params.camera.translation[0],
                                params.camera.translation[1],
                                params.camera.translation[2]);
    const double focal = (params.camera.width / 2.0) /
        std::tan(params.camera.hfov_deg * lab::kPi / 360.0);
    lab::Birdseye bev(params.camera, params.birdseye, rot, mount,
                      params.camera.mount_height_m, focal);
    const Eigen::VectorXf prior = bev.rowPrior(params.segmentation.far_row_prior);

    int failures = 0;
    for (const auto& item : manifest["cases"]) {
      const std::string name = item["name"].get<std::string>();
      const auto frame_bytes = readBytes(fixtures / (name + "_frame.bin"));
      if (static_cast<int>(frame_bytes.size()) != width * height * 3) {
        throw std::runtime_error("frame size mismatch: " + name);
      }
      const auto result = lab::perceive(frame_bytes.data(), bev, prior,
                                        params.segmentation, params.fit);

      const auto posterior_bytes = readBytes(fixtures / (name + "_posterior.bin"));
      std::vector<float> expected_posterior(posterior_bytes.size() / sizeof(float));
      std::memcpy(expected_posterior.data(), posterior_bytes.data(),
                  posterior_bytes.size());
      // Python stores the posterior row-major; Eigen is column-major.
      double posterior_delta = 0.0;
      for (int row = 0; row < grid_rows; ++row) {
        for (int col = 0; col < grid_cols; ++col) {
          const float expected = expected_posterior[row * grid_cols + col];
          posterior_delta = std::max(posterior_delta, static_cast<double>(
              std::abs(result.posterior(row, col) - expected)));
        }
      }

      const auto fit = item["fit"];
      const auto seg = item["segmentation"];
      const double a_delta = std::abs(result.fit.a - fit["a"].get<double>());
      const double b_delta = std::abs(result.fit.b - fit["b"].get<double>());
      const double c_delta = std::abs(result.fit.c - fit["c"].get<double>());
      const double residual_delta =
          std::abs(result.fit.residual_m - fit["residual_m"].get<double>());
      const double confidence_delta =
          std::abs(result.fit.confidence - fit["confidence"].get<double>());
      const double mu_dark_delta =
          std::abs(result.segmentation.mu_dark - seg["mu_dark"].get<double>());
      const double mu_light_delta =
          std::abs(result.segmentation.mu_light - seg["mu_light"].get<double>());

      std::vector<double> point_delta;
      for (const char* key : {"d", "x", "w", "mass"}) {
        const auto expected = readDoubles(fixtures / (name + "_" + key + ".bin"));
        const auto& actual = std::string(key) == "d" ? result.points.d
                           : std::string(key) == "x" ? result.points.x
                           : std::string(key) == "w" ? result.points.w
                                                     : result.points.mass;
        point_delta.push_back(maxAbs(actual, expected));
      }

      const bool ok = posterior_delta <= 5e-4 && a_delta <= 1e-5 &&
          b_delta <= 1e-5 && c_delta <= 1e-6 && residual_delta <= 1e-6 &&
          confidence_delta <= 1e-4 && mu_dark_delta <= 1e-4 &&
          mu_light_delta <= 1e-4 &&
          std::all_of(point_delta.begin(), point_delta.end(),
                      [](double value) { return value <= 1e-4; });
      if (!ok) ++failures;
      std::cout << (ok ? "PASS " : "FAIL ") << name
                << " posterior=" << posterior_delta
                << " a=" << a_delta << " b=" << b_delta
                << " c=" << c_delta << " conf=" << confidence_delta
                << "\n";
    }
    std::cout << "golden cases: " << manifest["cases"].size()
              << " failures: " << failures << "\n";
    return failures == 0 ? 0 : 1;
  } catch (const std::exception& exc) {
    std::cerr << "parity test error: " << exc.what() << "\n";
    return 2;
  }
}
