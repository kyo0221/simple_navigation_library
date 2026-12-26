#pragma once

namespace simple_navigation {

struct KinematicLimits {
  double min_vel_x{0.0};
  double max_vel_x{0.5};
  double min_vel_y{0.0};
  double max_vel_y{0.0};
  double min_vel_theta{-1.0};
  double max_vel_theta{1.0};
  double max_accel_x{1.0};
  double max_accel_y{1.0};
  double max_accel_theta{2.0};
};

}
