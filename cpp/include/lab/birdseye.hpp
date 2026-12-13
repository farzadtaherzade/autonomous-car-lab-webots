#pragma once
#include <Eigen/Core>
#include <cstdint>
#include <vector>

#include "lab/params.hpp"

namespace lab {

class Birdseye {
 public:
  Birdseye(const CameraParams& camera, const BirdseyeParams& grid,
           const Eigen::Matrix3d& rot, const Eigen::Vector3d& mount,
           double height, double focal);

  int rows() const { return rows_; }
  int cols() const { return cols_; }
  const Eigen::VectorXf& d() const { return d_; }
  const Eigen::VectorXf& lat() const { return lat_; }
  const Eigen::MatrixXf& valid() const { return valid_; }

  Eigen::MatrixXf rowPrior(double far_prior) const;
  Eigen::MatrixXf warp(const uint8_t* data, int channels) const;
  Eigen::MatrixXf warpFloat(const float* data, int channels) const;

 private:
  template <typename T>
  Eigen::MatrixXf warpImpl(const T* data, int channels, float scale) const;

  int rows_{0};
  int cols_{0};
  int image_w_{0};
  int image_h_{0};
  double focal_{0.0};
  double cx_{0.0};
  double cy_{0.0};
  Eigen::VectorXf d_;
  Eigen::VectorXf lat_;
  Eigen::MatrixXi u0_;
  Eigen::MatrixXi u1_;
  Eigen::MatrixXi v0_;
  Eigen::MatrixXi v1_;
  Eigen::MatrixXf du_;
  Eigen::MatrixXf dv_;
  Eigen::MatrixXf valid_;
};

}  // namespace lab
