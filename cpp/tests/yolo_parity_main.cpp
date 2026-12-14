// Offline YOLO parity harness: loads a PPM frame, runs the C++ detector +
// perceiveYolo on it, and prints/writes the quantities the Python side
// produces from Ultralytics (det_conf, mask_px, fit confidence/coverage,
// posterior and mask binaries) so the two can be compared numerically.
//
// Usage: yolo_parity <model.onnx> <frame.ppm> <out_prefix>
//   writes <out_prefix>_mask.bin (float32, HxW row-major)
//          <out_prefix>_posterior.bin (float32, rows x cols)

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "lab/birdseye.hpp"
#include "lab/config.hpp"
#include "lab/math_constants.hpp"
#include "lab/params.hpp"
#include "lab/perception.hpp"
#include "lab/yolo.hpp"

namespace {

std::vector<uint8_t> readPpm(const std::string& path, int& width, int& height) {
  std::ifstream in(path, std::ios::binary);
  std::string magic;
  in >> magic;
  if (magic != "P6") {
    std::cerr << "not a P6 PPM: " << path << "\n";
    return {};
  }
  int maxval = 255;
  in >> width >> height >> maxval;
  in.get();
  (void)maxval;
  std::vector<uint8_t> data(static_cast<size_t>(width) * height * 3);
  in.read(reinterpret_cast<char*>(data.data()), data.size());
  return data;
}

template <typename T>
void writeBin(const std::string& path, const T* data, size_t n) {
  std::ofstream out(path, std::ios::binary);
  out.write(reinterpret_cast<const char*>(data), n * sizeof(T));
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 4) {
    std::cerr << "usage: yolo_parity <model.onnx> <frame.ppm> <out_prefix>\n";
    return 2;
  }
  const std::string model = argv[1];
  const std::string prefix = argv[3];

  int width = 0, height = 0;
  const std::vector<uint8_t> frame = readPpm(argv[2], width, height);
  if (frame.empty()) return 2;

  // The project root is only used to read .env; defaults are enough for
  // parity (the Python side reads the same values from the same config).
  const std::filesystem::path root =
      std::filesystem::path(__FILE__).parent_path().parent_path().parent_path();
  const lab::Config config(root);
  const lab::Params params = lab::Params::load(config);

  std::shared_ptr<lab::YoloBackend> backend = lab::makeOnnxRuntimeBackend();
  if (!backend) backend = lab::makeOpenCvDnnBackend();
  lab::Yolo detector(model, params.yolo.imgsz, params.yolo.conf,
                     params.yolo.class_line, backend);
  if (!detector.valid()) {
    std::cerr << "detector load failed: " << detector.error() << "\n";
    return 1;
  }
  const double warm_ms = detector.warm_up(frame.data(), width, height);

  // Raw mask (for comparison against the Python mask).
  std::vector<float> mask;
  const lab::Yolo::Detection det = detector.detect(frame.data(), width, height, mask);
  writeBin(prefix + "_mask.bin", mask.data(), mask.size());

  // Same default geometry the Python Birdseye builds from params.CAMERA
  // (pitch-derived rotation, translation as mount, hfov-derived focal), so
  // both sides warp through an identical grid.
  const double pitch = params.camera.pitch_deg * lab::kPi / 180.0;
  const double cp = std::cos(pitch);
  const double sp = std::sin(pitch);
  Eigen::Matrix3d rot;
  // columns: camera +X (right), +Y (up), +Z (backward)
  rot << 0.0, sp, -cp,
         0.0, cp,  sp,
         1.0, 0.0, 0.0;
  const Eigen::Vector3d mount(params.camera.translation[0], params.camera.translation[1],
                              params.camera.translation[2]);
  const double focal = (params.camera.width / 2.0) /
                       std::tan(params.camera.hfov_deg * lab::kPi / 180.0 / 2.0);
  lab::Birdseye bev(params.camera, params.birdseye, rot, mount,
                    params.camera.mount_height_m, focal);
  (void)warm_ms;
  const Eigen::VectorXf prior = bev.rowPrior(params.segmentation.far_row_prior);
  const lab::PerceptionResult result =
      lab::perceiveYolo(frame.data(), width, height, detector, bev, prior, params.fit);

  // Posterior in row-major order for byte-comparison with NumPy.
  std::vector<float> posterior(static_cast<size_t>(result.posterior.rows()) *
                               result.posterior.cols());
  for (int i = 0; i < result.posterior.rows(); ++i) {
    for (int j = 0; j < result.posterior.cols(); ++j) {
      posterior[static_cast<size_t>(i) * result.posterior.cols() + j] =
          result.posterior(i, j);
    }
  }
  writeBin(prefix + "_posterior.bin", posterior.data(), posterior.size());

  // Raw tensor dump (first anchors) for debugging backend discrepancies.
  std::cout << "raw rows " << backend->output0_rows() << " cols "
            << backend->output0_cols() << " proto " << backend->proto_height() << "x"
            << backend->proto_width() << "\n";

  std::cout << std::fixed << std::setprecision(6)
            << "backend " << backend->name() << "\n"
            << "det_conf " << (result.detection ? result.detection->det_conf : 0.0)
            << "\n"
            << "mask_px " << (result.detection ? result.detection->mask_px : 0) << "\n"
            << "infer_ms " << (result.detection ? result.detection->infer_ms : 0.0)
            << "\n"
            << "conf " << result.fit.confidence << "\n"
            << "coverage " << result.fit.coverage << "\n"
            << "residual_m " << result.fit.residual_m << "\n"
            << "n_points " << result.fit.n_points << "\n"
            << "raw_det_conf " << det.det_conf << "\n"
            << "raw_mask_px " << det.mask_px << "\n";
  return 0;
}