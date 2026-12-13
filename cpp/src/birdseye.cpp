#include "lab/birdseye.hpp"

#include <algorithm>
#include <cmath>

namespace lab {

Birdseye::Birdseye(const CameraParams& camera, const BirdseyeParams& grid,
                   const Eigen::Matrix3d& rot, const Eigen::Vector3d& mount,
                   double height, double focal)
    : image_w_(camera.width), image_h_(camera.height), focal_(focal),
      cx_(camera.width / 2.0), cy_(camera.height / 2.0) {
  rows_ = static_cast<int>(std::round((grid.forward_max_m - grid.forward_min_m) /
                                      grid.resolution_m));
  cols_ = static_cast<int>(std::round((2.0 * grid.lateral_half_m) /
                                      grid.resolution_m));
  d_.resize(rows_);
  lat_.resize(cols_);
  for (int i = 0; i < rows_; ++i) {
    d_[i] = static_cast<float>(grid.forward_min_m + (i + 0.5) * grid.resolution_m);
  }
  for (int j = 0; j < cols_; ++j) {
    lat_[j] = static_cast<float>(-grid.lateral_half_m + (j + 0.5) * grid.resolution_m);
  }

  u0_.resize(rows_, cols_);
  u1_.resize(rows_, cols_);
  v0_.resize(rows_, cols_);
  v1_.resize(rows_, cols_);
  du_.resize(rows_, cols_);
  dv_.resize(rows_, cols_);
  valid_.resize(rows_, cols_);

  for (int i = 0; i < rows_; ++i) {
    for (int j = 0; j < cols_; ++j) {
      Eigen::Vector3d point(d_[i], -height, lat_[j]);
      Eigen::Vector3d q = rot.transpose() * (point - mount);
      double depth = -q.z();
      bool depth_ok = depth > 1e-3;
      if (!depth_ok) depth = 1.0;
      double u = cx_ + focal_ * q.x() / depth;
      double v = cy_ - focal_ * q.y() / depth;
      bool inside = u >= 0.0 && u <= image_w_ - 1.0 && v >= 0.0 &&
                    v <= image_h_ - 1.0 && depth_ok;
      valid_(i, j) = inside ? 1.0f : 0.0f;
      double uc = std::clamp(u, 0.0, image_w_ - 1.0);
      double vc = std::clamp(v, 0.0, image_h_ - 1.0);
      int u0 = static_cast<int>(std::floor(uc));
      int v0 = static_cast<int>(std::floor(vc));
      u0_(i, j) = u0;
      v0_(i, j) = v0;
      u1_(i, j) = std::min(u0 + 1, image_w_ - 1);
      v1_(i, j) = std::min(v0 + 1, image_h_ - 1);
      du_(i, j) = static_cast<float>(uc - u0);
      dv_(i, j) = static_cast<float>(vc - v0);
    }
  }
}

Eigen::MatrixXf Birdseye::rowPrior(double far_prior) const {
  Eigen::MatrixXf prior(rows_, 1);
  for (int i = 0; i < rows_; ++i) {
    double t = static_cast<double>(i) / std::max(1, rows_ - 1);
    prior(i, 0) = static_cast<float>(1.0 - (1.0 - far_prior) * t);
  }
  return prior;
}

template <typename T>
Eigen::MatrixXf Birdseye::warpImpl(const T* data, int channels, float scale) const {
  Eigen::MatrixXf out = Eigen::MatrixXf::Zero(rows_, cols_ * channels);
  for (int i = 0; i < rows_; ++i) {
    for (int j = 0; j < cols_; ++j) {
      if (valid_(i, j) == 0.0f) continue;
      const int x0 = u0_(i, j), x1 = u1_(i, j);
      const int y0 = v0_(i, j), y1 = v1_(i, j);
      const float wx = du_(i, j), wy = dv_(i, j);
      for (int c = 0; c < channels; ++c) {
        auto at = [&](int y, int x) -> float {
          return static_cast<float>(data[(static_cast<size_t>(y) * image_w_ + x) *
                                         channels + c]) * scale;
        };
        float top = at(y0, x0) * (1.0f - wx) + at(y0, x1) * wx;
        float bottom = at(y1, x0) * (1.0f - wx) + at(y1, x1) * wx;
        out(i, j * channels + c) = top * (1.0f - wy) + bottom * wy;
      }
    }
  }
  return out;
}

Eigen::MatrixXf Birdseye::warp(const uint8_t* data, int channels) const {
  return warpImpl(data, channels, 1.0f / 255.0f);
}

Eigen::MatrixXf Birdseye::warpFloat(const float* data, int channels) const {
  return warpImpl(data, channels, 1.0f);
}

}  // namespace lab
