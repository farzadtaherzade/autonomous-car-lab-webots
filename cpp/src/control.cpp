#include "lab/control.hpp"

#include <algorithm>
#include <cmath>

namespace lab {

ControlResult command(const FitResult& fit, double confidence, double integral,
                      double dt, const ControlParams& control,
                      const VehicleParams& vehicle) {
  ControlResult out;
  const double gate = 1.0 / (1.0 + std::exp(-control.confidence_slope *
                                            (confidence - control.confidence_mid)));
  out.speed_mps = control.speed_min_mps +
                  (control.speed_max_mps - control.speed_min_mps) * gate;
  out.lookahead_m = std::clamp(
      control.lookahead_base_m + control.lookahead_per_mps * out.speed_mps,
      control.lookahead_min_m, control.lookahead_max_m);
  out.target_offset_m = lateralAt(fit, out.lookahead_m);
  out.curvature = 2.0 * out.target_offset_m /
                  (out.lookahead_m * out.lookahead_m +
                   out.target_offset_m * out.target_offset_m + 1e-9);

  out.omega_ff = -out.speed_mps * out.curvature;
  out.lateral_error_m = lateralAt(fit, control.error_distance_m);
  out.integral = std::clamp(integral + out.lateral_error_m * dt,
                            -control.integral_limit, control.integral_limit);
  out.omega_fb = -(control.lateral_kp * out.lateral_error_m +
                   control.lateral_ki * out.integral);
  out.omega = std::clamp(out.omega_ff + out.omega_fb,
                         -control.yaw_rate_limit, control.yaw_rate_limit);

  const double half = vehicle.track_width_m / 2.0;
  const double limit = control.wheel_speed_limit_mps;
  out.v_left_mps = std::clamp(out.speed_mps - out.omega * half, -limit, limit);
  out.v_right_mps = std::clamp(out.speed_mps + out.omega * half, -limit, limit);
  const double sign = vehicle.motor_sign / vehicle.wheel_radius_m;
  out.left_motor_rad_s = out.v_left_mps * sign;
  out.right_motor_rad_s = out.v_right_mps * sign;
  return out;
}

}  // namespace lab
