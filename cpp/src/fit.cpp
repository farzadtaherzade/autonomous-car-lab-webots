#include "lab/fit.hpp"

#include <algorithm>
#include <cmath>
#include <Eigen/LU>

namespace lab {
namespace {
constexpr double EPS = 1e-6;
}

CentrePoints centrePoints(const Eigen::MatrixXf& posterior,
                          const Eigen::VectorXf& d, const Eigen::VectorXf& lat,
                          const Eigen::VectorXf& prior, int stride,
                          double mass_half) {
  CentrePoints out;
  const int step = std::max(1, stride);
  for (int i = 0; i < posterior.rows(); i += step) {
    double mass = 0.0;
    double offset_sum = 0.0;
    for (int j = 0; j < posterior.cols(); ++j) {
      const double w = static_cast<double>(posterior(i, j)) *
                       static_cast<double>(prior(i, 0));
      mass += w;
      offset_sum += w * static_cast<double>(lat(j));
    }
    const double told = offset_sum / (mass + EPS);
    const double trust = mass / (mass + mass_half);
    out.d.push_back(static_cast<double>(d(i)));
    out.x.push_back(told);
    out.w.push_back(trust);
    out.mass.push_back(mass);
  }
  return out;
}

FitResult fitPath(const CentrePoints& points, const FitParams& settings) {
  FitResult out;
  const int n = static_cast<int>(points.d.size());
  out.n_points = n;
  if (n < 3) return out;

  Eigen::MatrixXd design(n, 3);
  for (int i = 0; i < n; ++i) {
    design(i, 0) = points.d[i] * points.d[i];
    design(i, 1) = points.d[i];
    design(i, 2) = 1.0;
  }
  Eigen::VectorXd x(n), w(n);
  for (int i = 0; i < n; ++i) {
    x[i] = points.x[i];
    w[i] = points.w[i];
  }

  Eigen::VectorXd robust = Eigen::VectorXd::Ones(n);
  Eigen::Vector3d beta = Eigen::Vector3d::Zero();
  for (int iteration = 0; iteration < settings.irls_iterations; ++iteration) {
    const Eigen::VectorXd ww = w.array() * robust.array();
    Eigen::MatrixXd weighted = design;
    for (int i = 0; i < n; ++i) weighted.row(i) *= ww[i];
    const Eigen::Matrix3d normal = design.transpose() * weighted;
    const Eigen::Vector3d rhs = design.transpose() * (ww.array() * x.array()).matrix();
    Eigen::Matrix3d regularised = normal;
    regularised.diagonal().array() += 1e-9;
    beta = regularised.partialPivLu().solve(rhs);
    const Eigen::VectorXd residual = x - design * beta;
    robust.array() = 1.0 / (1.0 + (residual.array() / settings.huber_scale_m).square());
  }

  const Eigen::VectorXd ww = w.array() * robust.array();
  const Eigen::VectorXd residual = x - design * beta;
  const double denom = ww.sum() + EPS;
  out.a = beta[0];
  out.b = beta[1];
  out.c = beta[2];
  out.residual_m = std::sqrt((ww.array() * residual.array().square()).sum() / denom);
  double trust_sum = 0.0;
  for (double value : points.w) trust_sum += value;
  out.point_mass = trust_sum;
  const double full = std::max(settings.coverage_full, EPS);
  out.coverage = std::clamp(trust_sum / std::max(n, 1) / full, 0.0, 1.0);
  return out;
}

double lateralAt(const FitResult& fit, double d) {
  return fit.a * d * d + fit.b * d + fit.c;
}

double assess(const FitResult& fit, const SegmentationInfo& info,
              const FitParams& settings) {
  const double coverage = std::clamp(fit.coverage, 0.0, 1.0);
  const double quality = std::exp(-std::pow(
      fit.residual_m / std::max(settings.residual_tolerance_m, 1e-9), 2.0));
  const double contrast = std::clamp(info.contrast / 0.25, 0.0, 1.0);
  return std::clamp(coverage * quality * contrast, 0.0, 1.0);
}

}  // namespace lab
