#include "lab/math_constants.hpp"
#include "lab/calibration.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <utility>
#include <vector>

namespace lab {

Eigen::Matrix3d matrixFromFlat(const double* values) {
  Eigen::Matrix3d matrix;
  matrix << values[0], values[1], values[2],
            values[3], values[4], values[5],
            values[6], values[7], values[8];
  return matrix;
}

Calibration measure(const double* robot_position, const double* robot_orientation,
                    const double* camera_position, const double* camera_orientation,
                    const Eigen::Vector3d& expected_mount) {
  const Eigen::Vector3d p_robot(robot_position);
  const Eigen::Vector3d p_cam(camera_position);
  const Eigen::Matrix3d m_robot = matrixFromFlat(robot_orientation);
  const Eigen::Matrix3d m_cam = matrixFromFlat(camera_orientation);
  Eigen::Matrix3d axes;
  axes << 0.0, 0.0, -1.0,
          -1.0, 0.0, 0.0,
          0.0, 1.0, 0.0;

  struct Candidate {
    double error;
    std::string name;
    Eigen::Matrix3d r_robot;
    Eigen::Matrix3d r_cam;
    Eigen::Vector3d mount;
  };
  std::vector<Candidate> candidates;
  for (const auto& item : {std::pair<const char*, int>{"columns", 0},
                           std::pair<const char*, int>{"rows", 1}}) {
    const Eigen::Matrix3d r_robot = item.second ? m_robot.transpose() : m_robot;
    const Eigen::Matrix3d r_cam = item.second ? m_cam.transpose() : m_cam;
    const Eigen::Vector3d mount = r_robot.transpose() * (p_cam - p_robot);
    candidates.push_back({(mount - expected_mount).norm(), item.first,
                          r_robot, r_cam, mount});
  }
  const auto best = std::min_element(candidates.begin(), candidates.end(),
                                     [](const Candidate& a, const Candidate& b) {
                                       return a.error < b.error;
                                     });

  Calibration cal;
  cal.rot = best->r_robot.transpose() * best->r_cam * axes;
  cal.forward = -cal.rot.col(2);
  cal.pitch_deg = std::atan2(-cal.forward.y(),
                             std::hypot(cal.forward.x(), cal.forward.z())) *
                  180.0 / lab::kPi;
  cal.mount = best->mount;
  cal.height = p_robot.y();
  cal.reading = best->name;
  cal.mount_error_m = best->error;
  return cal;
}

std::string describe(const Calibration& cal) {
  const Eigen::Vector3d right = cal.rot.col(0);
  const Eigen::Vector3d up = cal.rot.col(1);
  const double roll = std::atan2(right.y(), right.z()) * 180.0 / lab::kPi;
  std::ostringstream out;
  out << "mount " << cal.mount.x() << " " << cal.mount.y() << " " << cal.mount.z()
      << " pitch " << cal.pitch_deg << " deg roll " << roll << " deg fwd "
      << cal.forward.x() << " " << cal.forward.y() << " " << cal.forward.z()
      << " up " << up.x() << " " << up.y() << " " << up.z()
      << " reading " << cal.reading << " (offset error "
      << cal.mount_error_m * 1000.0 << " mm)";
  return out.str();
}

CameraMeta displayMeta(const Calibration& cal) {
  const Eigen::Vector3d right = cal.rot.col(0);
  CameraMeta meta;
  meta.mount = {cal.mount.x(), cal.mount.y(), cal.mount.z()};
  meta.pitch_deg = cal.pitch_deg;
  meta.roll_deg = std::atan2(right.y(), right.z()) * 180.0 / lab::kPi;
  meta.yaw_deg = std::atan2(cal.forward.z(), cal.forward.x()) * 180.0 / lab::kPi;
  meta.reading = cal.reading;
  meta.mount_error_m = cal.mount_error_m;
  return meta;
}

}  // namespace lab
