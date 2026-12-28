#pragma once

#include <algorithm>

#include "simple_navigation/core/types.hpp"
#include "simple_navigation/motion/kinematic_limits.hpp"

namespace simple_navigation {

inline double applyAccelerationLimit(double desired, double current,
                                     double max_accel, double dt) {
  const double max_delta = max_accel * dt;
  return current + std::clamp(desired - current, -max_delta, max_delta);
}

// Limit velocity changes by acceleration and speed bounds.
inline Twist2D applyLimits(const Twist2D& desired, const Twist2D& current,
                           const KinematicLimits& limits, double dt) {
  Twist2D output;
  output.vx = std::clamp(
      applyAccelerationLimit(desired.vx, current.vx, limits.max_accel_x, dt),
      limits.min_vel_x, limits.max_vel_x);
  output.vy = std::clamp(
      applyAccelerationLimit(desired.vy, current.vy, limits.max_accel_y, dt),
      limits.min_vel_y, limits.max_vel_y);
  output.wz = std::clamp(applyAccelerationLimit(desired.wz, current.wz,
                                                limits.max_accel_theta, dt),
                         limits.min_vel_theta, limits.max_vel_theta);
  return output;
}

}
