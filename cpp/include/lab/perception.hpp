#pragma once
#include <Eigen/Core>
#include <optional>

#include "lab/birdseye.hpp"
#include "lab/fit.hpp"
#include "lab/params.hpp"
#include "lab/segmentation.hpp"

namespace lab {

class Yolo;

struct DetectionInfo {
  double det_conf{0.0};
  int mask_px{0};
  double infer_ms{0.0};
};

struct PerceptionResult {
  Eigen::MatrixXf bev_rgb;
  Eigen::MatrixXf posterior;
  SegmentationInfo segmentation;
  CentrePoints points;
  FitResult fit;
  std::optional<DetectionInfo> detection;
};

PerceptionResult perceive(const uint8_t* frame_bgr, const Birdseye& bev,
                          const Eigen::VectorXf& prior,
                          const SegmentationParams& seg_settings,
                          const FitParams& fit_settings);

// YOLO path: mask from the detector is warped into bird's-eye space and fed
// through the same centre-points/fit chain as the classical path. Declared
// here and implemented alongside the YOLO source (only linked when
// LAB_BUILD_YOLO is on) so the controller does not depend on OpenCV types.
PerceptionResult perceiveYolo(const uint8_t* frame_bgr, int width, int height,
                              Yolo& detector, const Birdseye& bev,
                              const Eigen::VectorXf& prior,
                              const FitParams& fit_settings);

}  // namespace lab
