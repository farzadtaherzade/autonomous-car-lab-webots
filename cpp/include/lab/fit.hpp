#pragma once
#include <Eigen/Core>
#include <vector>

#include "lab/params.hpp"
#include "lab/segmentation.hpp"

namespace lab {

struct Points {
  std::vector<double> d;
  std::vector<double> x;
  std::vector<double> w;
  std::vector<double> mass;
};

struct FitResult {
  double a{0.0};
  double b{0.0};
  double c{0.0};
  double residual_m{0.0};
  double coverage{0.0};
  double point_mass{0.0};
  int n_points{0};
  double confidence{0.0};
};

struct CentrePoints {
  std::vector<double> d;
  std::vector<double> x;
  std::vector<double> w;
  std::vector<double> mass;
};

CentrePoints centrePoints(const Eigen::MatrixXf& posterior,
                          const Eigen::VectorXf& d, const Eigen::VectorXf& lat,
                          const Eigen::VectorXf& prior, int stride,
                          double mass_half);
FitResult fitPath(const CentrePoints& points, const FitParams& settings);
double lateralAt(const FitResult& fit, double d);
double assess(const FitResult& fit, const SegmentationInfo& info,
              const FitParams& settings);

}  // namespace lab
