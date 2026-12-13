#include "lab/perception.hpp"

namespace lab {

PerceptionResult perceive(const uint8_t* frame_bgr, const Birdseye& bev,
                          const Eigen::VectorXf& prior,
                          const SegmentationParams& seg_settings,
                          const FitParams& fit_settings) {
  PerceptionResult result;
  result.bev_rgb = bev.warp(frame_bgr, 3);
  const Eigen::MatrixXf luminance = toLuminance(result.bev_rgb);
  const SegmentationResult segmented = linePosterior(luminance, seg_settings,
                                                     bev.valid());
  result.posterior = segmented.posterior;
  result.segmentation = segmented.info;
  result.points = centrePoints(result.posterior, bev.d(), bev.lat(), prior,
                               fit_settings.row_stride, fit_settings.mass_half);
  result.fit = fitPath(result.points, fit_settings);
  result.fit.confidence = assess(result.fit, result.segmentation, fit_settings);
  return result;
}

}  // namespace lab
