#include "lab/perception.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include "lab/yolo.hpp"

namespace lab {

// Port of yolo_perception.perceive_yolo: warp the detector mask into
// bird's-eye space, then run the same centre-points/fit chain as the
// classical path. Confidence = clip(coverage * quality * det_conf).
PerceptionResult perceiveYolo(const uint8_t* frame_bgr, int width, int height,
                              Yolo& detector, const Birdseye& bev,
                              const Eigen::VectorXf& prior,
                              const FitParams& fit_settings) {
  PerceptionResult result;
  std::vector<float> mask;
  const Yolo::Detection detection = detector.detect(frame_bgr, width, height, mask);

  result.bev_rgb = bev.warp(frame_bgr, 3);
  const Eigen::MatrixXf warped = bev.warpFloat(mask.data(), 1);
  result.posterior = warped.array() * bev.valid().array();

  result.points = centrePoints(result.posterior, bev.d(), bev.lat(), prior,
                               fit_settings.row_stride, fit_settings.mass_half);
  result.fit = fitPath(result.points, fit_settings);
  const double ratio = fit_settings.residual_tolerance_m > 0.0
                           ? result.fit.residual_m / fit_settings.residual_tolerance_m
                           : 0.0;
  const double quality = std::exp(-(ratio * ratio));
  result.fit.confidence = std::clamp(
      result.fit.coverage * quality * detection.det_conf, 0.0, 1.0);

  // Segmentation stats from the posterior mask, mirroring Python.
  const Eigen::MatrixXf luminance = toLuminance(result.bev_rgb);
  double dark_sum = 0.0;
  double light_sum = 0.0;
  int dark_n = 0;
  int light_n = 0;
  int valid_n = 0;
  for (int i = 0; i < result.posterior.rows(); ++i) {
    for (int j = 0; j < result.posterior.cols(); ++j) {
      const bool valid = bev.valid()(i, j) > 0.0f;
      if (valid) ++valid_n;
      const bool dark = result.posterior(i, j) > 0.5f;
      if (dark) {
        dark_sum += luminance(i, j);
        ++dark_n;
      } else if (valid) {
        light_sum += luminance(i, j);
        ++light_n;
      }
    }
  }
  result.segmentation.mu_dark = dark_n ? dark_sum / dark_n : 0.0;
  result.segmentation.mu_light = light_n ? light_sum / light_n : 0.0;
  result.segmentation.contrast = dark_n ? 1.0 : 0.0;
  result.segmentation.line_fraction =
      valid_n ? static_cast<double>(dark_n) / valid_n : 0.0;

  result.detection = DetectionInfo{detection.det_conf, detection.mask_px,
                                   detection.infer_ms};
  return result;
}

}  // namespace lab
