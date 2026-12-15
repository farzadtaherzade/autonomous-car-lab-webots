#pragma once
#include <nlohmann/json_fwd.hpp>
#include <vector>

namespace lab {

struct Projection {
  double s{0.0};
  double lateral{0.0};
  double distance{0.0};
  double fraction{0.0};
};

class Course {
 public:
  static Course fromJson(const nlohmann::json& data);
  Projection project(double x, double z) const;
  double length() const { return length_; }
  const std::vector<double>& points() const { return points_; }
  double startX() const { return start_x_; }
  double startZ() const { return start_z_; }
  double startYaw() const { return start_yaw_; }

 private:
  std::vector<double> points_;
  std::vector<double> segment_length_;
  std::vector<double> segment_dir_;
  std::vector<double> cumulative_;
  double length_{0.0};
  double start_x_{0.0};
  double start_z_{0.0};
  double start_yaw_{0.0};
};

}  // namespace lab
