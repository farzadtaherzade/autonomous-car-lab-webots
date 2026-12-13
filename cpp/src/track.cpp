#include "lab/track.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <nlohmann/json.hpp>

namespace lab {

Course Course::fromJson(const std::filesystem::path& path) {
  std::ifstream in(path);
  nlohmann::json data;
  in >> data;
  Course course;
  const auto& points_json = data["points"];
  for (size_t i = 0; i < points_json.size(); ++i) {
    course.points_.push_back(points_json[i].at(0).get<double>());
    course.points_.push_back(points_json[i].at(1).get<double>());
  }
  for (size_t i = 0; i + 3 < course.points_.size(); i += 2) {
    const double dx = course.points_[i + 2] - course.points_[i];
    const double dz = course.points_[i + 3] - course.points_[i + 1];
    const double len = std::hypot(dx, dz);
    course.segment_length_.push_back(len);
    course.segment_dir_.push_back(dx / len);
    course.segment_dir_.push_back(dz / len);
  }
  course.cumulative_.push_back(0.0);
  for (double len : course.segment_length_) {
    course.cumulative_.push_back(course.cumulative_.back() + len);
  }
  course.length_ = data.contains("course_length_m")
                       ? data["course_length_m"].get<double>()
                       : course.cumulative_.back();
  if (data.contains("start")) {
    course.start_x_ = data["start"].value("x", 0.0);
    course.start_z_ = data["start"].value("z", 0.0);
    course.start_yaw_ = data["start"].value("yaw", 0.0);
  }
  return course;
}

Projection Course::project(double x, double z) const {
  size_t best = 0;
  double best_distance = std::numeric_limits<double>::infinity();
  double best_t = 0.0;
  const size_t n = segment_length_.size();
  for (size_t i = 0; i < n; ++i) {
    const double px = points_[2 * i];
    const double pz = points_[2 * i + 1];
    const double dx = segment_dir_[2 * i];
    const double dz = segment_dir_[2 * i + 1];
    double t = ((x - px) * dx + (z - pz) * dz) / segment_length_[i];
    t = std::clamp(t, 0.0, 1.0);
    const double cx = px + dx * t * segment_length_[i];
    const double cz = pz + dz * t * segment_length_[i];
    const double distance = std::hypot(x - cx, z - cz);
    if (distance < best_distance) {
      best_distance = distance;
      best = i;
      best_t = t;
    }
  }
  const double dx = points_[2 * best];
  const double dz = points_[2 * best + 1];
  const double ux = segment_dir_[2 * best];
  const double uz = segment_dir_[2 * best + 1];
  const double cx = dx + ux * best_t * segment_length_[best];
  const double cz = dz + uz * best_t * segment_length_[best];
  const double lateral = (x - cx) * (-uz) + (z - cz) * ux;
  const double s = cumulative_[best] + best_t * segment_length_[best];
  return {s, lateral, best_distance, length_ ? s / length_ : 0.0};
}

}  // namespace lab
