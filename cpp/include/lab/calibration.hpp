#pragma once
#include <Eigen/Core>
#include <string>
#include <vector>

namespace lab {

struct Calibration {
  Eigen::Matrix3d rot{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d mount{Eigen::Vector3d::Zero()};
  Eigen::Vector3d forward{Eigen::Vector3d::UnitX()};
  double height{0.0};
  double pitch_deg{0.0};
  std::string reading;
  double mount_error_m{0.0};
};

struct CameraMeta {
  std::vector<double> mount{0.0, 0.0, 0.0};
  double pitch_deg{0.0};
  double roll_deg{0.0};
  double yaw_deg{0.0};
  std::string reading;
  double mount_error_m{0.0};
};

Eigen::Matrix3d matrixFromFlat(const double* values);
Calibration measure(const double* robot_position, const double* robot_orientation,
                    const double* camera_position, const double* camera_orientation,
                    const Eigen::Vector3d& expected_mount);
std::string describe(const Calibration& cal);
CameraMeta displayMeta(const Calibration& cal);

}  // namespace lab
