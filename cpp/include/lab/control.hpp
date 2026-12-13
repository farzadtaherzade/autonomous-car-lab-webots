#pragma once
#include "lab/fit.hpp"
#include "lab/params.hpp"

namespace lab {

struct ControlResult {
  double speed_mps{0.0};
  double lookahead_m{0.0};
  double target_offset_m{0.0};
  double curvature{0.0};
  double omega_ff{0.0};
  double omega_fb{0.0};
  double omega{0.0};
  double v_left_mps{0.0};
  double v_right_mps{0.0};
  double left_motor_rad_s{0.0};
  double right_motor_rad_s{0.0};
  double integral{0.0};
  double lateral_error_m{0.0};
};

ControlResult command(const FitResult& fit, double confidence, double integral,
                      double dt, const ControlParams& control,
                      const VehicleParams& vehicle);

}  // namespace lab
