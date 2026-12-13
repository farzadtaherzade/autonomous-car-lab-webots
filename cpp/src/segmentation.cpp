#include "lab/math_constants.hpp"
#include "lab/segmentation.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace lab {
namespace {

constexpr double EPS = 1e-6;

double pyRound4(double value) {
  return std::nearbyint(value * 10000.0) / 10000.0;
}

}  // namespace

double percentileLinear(const std::vector<double>& values, double q) {
  if (values.empty()) return 0.0;
  std::vector<double> sorted(values);
  std::sort(sorted.begin(), sorted.end());
  const double h = (static_cast<double>(sorted.size()) - 1.0) * q / 100.0;
  const int lo = static_cast<int>(std::floor(h));
  const int hi = static_cast<int>(std::ceil(h));
  const double frac = h - lo;
  return sorted[lo] * (1.0 - frac) + sorted[hi] * frac;
}

Eigen::MatrixXf toLuminance(const Eigen::MatrixXf& bev) {
  Eigen::MatrixXf lum(bev.rows(), bev.cols() / 3);
  for (int i = 0; i < bev.rows(); ++i) {
    for (int j = 0; j < lum.cols(); ++j) {
      lum(i, j) = 0.299f * bev(i, 3 * j) + 0.587f * bev(i, 3 * j + 1) +
                  0.114f * bev(i, 3 * j + 2);
    }
  }
  return lum;
}

SegmentationResult linePosterior(const Eigen::MatrixXf& luminance,
                                 const SegmentationParams& settings,
                                 const Eigen::MatrixXf& mask) {
  SegmentationResult result;
  const int rows = luminance.rows();
  const int cols = luminance.cols();
  result.posterior = Eigen::MatrixXf::Zero(rows, cols);

  std::vector<double> sample;
  for (int i = 0; i < rows; ++i) {
    for (int j = 0; j < cols; ++j) {
      if (mask(i, j) > 0.0f) sample.push_back(static_cast<double>(luminance(i, j)));
    }
  }
  const int n = static_cast<int>(sample.size());
  result.info.sample_cells = n;
  const int k = std::max(1, settings.components);
  if (n < 16) return result;

  std::vector<double> mu(k), var(k), weight(k, 1.0 / k);
  for (int j = 0; j < k; ++j) {
    const double q = settings.init_percentiles[std::min<size_t>(j,
                         settings.init_percentiles.size() - 1)];
    mu[j] = percentileLinear(sample, q);
  }
  double mean = 0.0;
  for (double v : sample) mean += v;
  mean /= n;
  double variance = 0.0;
  for (double v : sample) variance += (v - mean) * (v - mean);
  variance /= n;
  const double min_var = settings.min_sigma * settings.min_sigma;
  const double initial_var = std::max(variance, min_var);
  std::fill(var.begin(), var.end(), initial_var);

  std::vector<double> logp(static_cast<size_t>(k) * n);
  std::vector<double> resp(static_cast<size_t>(k) * n);
  for (int iteration = 0; iteration < settings.em_iterations; ++iteration) {
    for (int j = 0; j < k; ++j) {
      for (int i = 0; i < n; ++i) {
        const double diff = sample[i] - mu[j];
        logp[static_cast<size_t>(j) * n + i] =
            std::log(weight[j] + EPS) - 0.5 * std::log(2.0 * lab::kPi * var[j]) -
            diff * diff / (2.0 * var[j]);
      }
    }
    for (int i = 0; i < n; ++i) {
      double max_log = -std::numeric_limits<double>::infinity();
      for (int j = 0; j < k; ++j) {
        max_log = std::max(max_log, logp[static_cast<size_t>(j) * n + i]);
      }
      double sum = 0.0;
      for (int j = 0; j < k; ++j) {
        double e = std::exp(logp[static_cast<size_t>(j) * n + i] - max_log);
        resp[static_cast<size_t>(j) * n + i] = e;
        sum += e;
      }
      for (int j = 0; j < k; ++j) {
        resp[static_cast<size_t>(j) * n + i] /= sum + EPS;
      }
    }
    for (int j = 0; j < k; ++j) {
      double mass = EPS;
      double weighted = 0.0;
      for (int i = 0; i < n; ++i) {
        const double r = resp[static_cast<size_t>(j) * n + i];
        mass += r;
        weighted += r * sample[i];
      }
      mu[j] = weighted / mass;
      double v = 0.0;
      for (int i = 0; i < n; ++i) {
        const double r = resp[static_cast<size_t>(j) * n + i];
        const double diff = sample[i] - mu[j];
        v += r * diff * diff;
      }
      var[j] = std::max(v / mass, min_var);
      weight[j] = std::clamp(mass / n, EPS, 1.0);
    }
  }

  std::vector<int> order(k);
  for (int j = 0; j < k; ++j) order[j] = j;
  std::stable_sort(order.begin(), order.end(),
                   [&](int a, int b) { return mu[a] < mu[b]; });
  std::vector<double> sorted_mu(k), sorted_var(k), sorted_weight(k);
  for (int j = 0; j < k; ++j) {
    sorted_mu[j] = mu[order[j]];
    sorted_var[j] = var[order[j]];
    sorted_weight[j] = weight[order[j]];
  }
  mu.swap(sorted_mu);
  var.swap(sorted_var);
  weight.swap(sorted_weight);

  std::vector<double> grid_logp(static_cast<size_t>(k) * rows * cols);
  for (int i = 0; i < rows; ++i) {
    for (int j = 0; j < cols; ++j) {
      const double data = static_cast<double>(luminance(i, j));
      double max_log = -std::numeric_limits<double>::infinity();
      for (int c = 0; c < k; ++c) {
        const double diff = data - mu[c];
        const double value = std::log(weight[c] + EPS) -
                             0.5 * std::log(2.0 * lab::kPi * var[c]) -
                             diff * diff / (2.0 * var[c]);
        max_log = std::max(max_log, value);
        grid_logp[static_cast<size_t>(c) * rows * cols +
                  static_cast<size_t>(i) * cols + j] = value;
      }
      double sum = 0.0;
      std::vector<double> exps(k);
      for (int c = 0; c < k; ++c) {
        exps[c] = std::exp(grid_logp[static_cast<size_t>(c) * rows * cols +
                                     static_cast<size_t>(i) * cols + j] - max_log);
        sum += exps[c];
      }
      result.posterior(i, j) = static_cast<float>(exps[0] / (sum + EPS) * mask(i, j));
    }
  }

  result.info.mu_dark = mu[0];
  result.info.mu_light = mu.back();
  result.info.mu_middle = k > 1 ? mu[1] : mu[0];
  result.info.sigma_dark = std::sqrt(var[0]);
  result.info.contrast = k > 1 ? mu[1] - mu[0] : 0.0;
  for (double w : weight) result.info.weights.push_back(pyRound4(w));
  int line_cells = 0;
  int mask_cells = 0;
  for (int i = 0; i < rows; ++i) {
    for (int j = 0; j < cols; ++j) {
      if (mask(i, j) > 0.0f) ++mask_cells;
      if (result.posterior(i, j) > 0.5f) ++line_cells;
    }
  }
  result.info.line_fraction = static_cast<double>(line_cells) / std::max(1, mask_cells);
  return result;
}

}  // namespace lab
