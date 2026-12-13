#pragma once
#include <Eigen/Core>
#include <vector>

#include "lab/params.hpp"

namespace lab {

struct SegmentationInfo {
  double mu_dark{0.0};
  double mu_light{0.0};
  double mu_middle{0.0};
  double sigma_dark{0.0};
  double contrast{0.0};
  std::vector<double> weights;
  double line_fraction{0.0};
  int sample_cells{0};
};

struct SegmentationResult {
  Eigen::MatrixXf posterior;
  SegmentationInfo info;
};

Eigen::MatrixXf toLuminance(const Eigen::MatrixXf& bev);
SegmentationResult linePosterior(const Eigen::MatrixXf& luminance,
                                 const SegmentationParams& settings,
                                 const Eigen::MatrixXf& mask);
double percentileLinear(const std::vector<double>& values, double q);

}  // namespace lab
