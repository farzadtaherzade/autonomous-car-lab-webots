"""The control law: pure pursuit on the fitted path, differential drive out.

There is no ``if`` in here. Losing the line does not trigger a branch, it
lowers the confidence, which moves the speed down a sigmoid and lets the
steering authority fade out smoothly.
"""

from __future__ import annotations

import math

import numpy as np


def tune(control: dict, initial: dict, keys: set[int],
         max_lookahead_m: float) -> None:
    """Apply newly pressed Webots keys to this run's controller settings."""
    speed = "speed_max_mps"
    lookahead = "lookahead_max_m"
    if ord("R") in keys:
        control[speed], control[lookahead] = initial[speed], initial[lookahead]
        return
    for setting, up, down, low, high in (
        (speed, "U", "J", control["speed_min_mps"], control["wheel_speed_limit_mps"]),
        (lookahead, "I", "K", control["lookahead_min_m"], max_lookahead_m),
    ):
        delta = (ord(up) in keys) - (ord(down) in keys)
        if delta:
            control[setting] = min(max(control[setting] + 0.05 * delta, low),
                                   max(high, low, initial[setting]))


def speed_from_confidence(confidence: float, control: dict) -> float:
    """Smooth speed gate: full speed when the line is obvious, slow when it is not."""
    mid = control["confidence_mid"]
    slope = control["confidence_slope"]
    gate = 1.0 / (1.0 + math.exp(-slope * (confidence - mid)))
    lo = control["speed_min_mps"]
    hi = control["speed_max_mps"]
    return float(lo + (hi - lo) * gate)


def lookahead(speed: float, control: dict) -> float:
    raw = control["lookahead_base_m"] + control["lookahead_per_mps"] * speed
    return float(np.clip(raw, control["lookahead_min_m"], control["lookahead_max_m"]))


def lateral_at(fit: dict, distance: float) -> float:
    """Lateral offset of the fitted line ``distance`` metres ahead."""
    return float(fit["a"] * distance * distance + fit["b"] * distance + fit["c"])


def pure_pursuit(fit: dict, distance: float) -> tuple[float, float]:
    """Lateral offset and curvature of the fitted line at ``distance`` ahead."""
    x_t = lateral_at(fit, distance)
    kappa = 2.0 * x_t / (distance * distance + x_t * x_t + 1e-9)
    return float(x_t), float(kappa)


def command(fit: dict, confidence: float, integral: float, dt: float,
            control: dict, vehicle: dict) -> dict:
    """Return wheel velocities (rad/s) plus every intermediate term for the log.

    Sign conventions (robot frame: +x forward, +y up, +z right):
      * a positive yaw rate turns LEFT,
      * the line offset ``c`` and the pure-pursuit target ``x_t`` are positive
        to the right, so both enter the sum with a minus sign,
      * a left turn needs the right wheel faster: v_right = v + omega*W/2.
    """
    speed = speed_from_confidence(confidence, control)
    dist = lookahead(speed, control)
    x_t, kappa = pure_pursuit(fit, dist)

    omega_ff = -speed * kappa
    # علامت مثبت انحراف یعنی خط در سمت راست؛ بنابراین فرمان باید چپ بچرخد.
    # Cross-track error under the camera, not extrapolated back to the origin.
    error = lateral_at(fit, control["error_distance_m"])
    integral_new = float(np.clip(integral + error * dt,
                                 -control["integral_limit"],
                                 control["integral_limit"]))
    omega_fb = -(control["lateral_kp"] * error + control["lateral_ki"] * integral_new)
    omega = float(np.clip(omega_ff + omega_fb,
                          -control["yaw_rate_limit"], control["yaw_rate_limit"]))

    half = vehicle["track_width_m"] / 2.0
    limit = control["wheel_speed_limit_mps"]
    v_left = float(np.clip(speed - omega * half, -limit, limit))
    v_right = float(np.clip(speed + omega * half, -limit, limit))

    sign = vehicle.get("motor_sign", 1.0) / vehicle["wheel_radius_m"]
    return {
        "speed_mps": speed,
        "lookahead_m": dist,
        "target_offset_m": x_t,
        "curvature": kappa,
        "omega_ff": omega_ff,
        "omega_fb": omega_fb,
        "omega": omega,
        "v_left_mps": v_left,
        "v_right_mps": v_right,
        "left_motor_rad_s": v_left * sign,
        "right_motor_rad_s": v_right * sign,
        "integral": integral_new,
        "lateral_error_m": error,
    }
