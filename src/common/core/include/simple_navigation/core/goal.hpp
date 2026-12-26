#pragma once

#include <cmath>

#include "simple_navigation/core/math.hpp"
#include "simple_navigation/core/types.hpp"

namespace simple_navigation {

struct GoalTolerance {
  double xy{0.1};
  double yaw{0.1};
  double velocity{0.05};
};

inline bool isGoalReached(const Pose2D& pose, const Pose2D& goal,
                          const Twist2D& velocity,
                          const GoalTolerance& tolerance) {
  return distance(pose, goal) <= tolerance.xy &&
         std::abs(angleDifference(pose.yaw, goal.yaw)) <= tolerance.yaw &&
         std::hypot(velocity.vx, velocity.vy) <= tolerance.velocity &&
         std::abs(velocity.wz) <= tolerance.velocity;
}

}
