#pragma once

#include <cmath>
#include <memory>

#include "simple_navigation/core/math.hpp"
#include "simple_navigation/core/types.hpp"

namespace simple_navigation {

enum class MotionModel {
  kDifferential,
  kHolonomic,
};

class Kinematics {
 public:
  virtual ~Kinematics() = default;
  virtual Pose2D propagate(const Pose2D& pose, const Twist2D& twist,
                           double dt) const = 0;
};

class DifferentialDriveKinematics final : public Kinematics {
 public:
  // Integrate differential-drive motion along a circular arc.
  Pose2D propagate(const Pose2D& pose, const Twist2D& twist,
                   double dt) const override {
    Pose2D next = pose;
    if (std::abs(twist.wz) < kEpsilon) {
      next.x += twist.vx * std::cos(pose.yaw) * dt;
      next.y += twist.vx * std::sin(pose.yaw) * dt;
    } else {
      const double yaw = pose.yaw + twist.wz * dt;
      next.x += twist.vx / twist.wz * (std::sin(yaw) - std::sin(pose.yaw));
      next.y -= twist.vx / twist.wz * (std::cos(yaw) - std::cos(pose.yaw));
      next.yaw = normalizeAngle(yaw);
    }
    return next;
  }
};

class HolonomicKinematics final : public Kinematics {
 public:
  Pose2D propagate(const Pose2D& pose, const Twist2D& twist,
                   double dt) const override {
    const double c = std::cos(pose.yaw);
    const double s = std::sin(pose.yaw);
    return {pose.x + (c * twist.vx - s * twist.vy) * dt,
            pose.y + (s * twist.vx + c * twist.vy) * dt,
            normalizeAngle(pose.yaw + twist.wz * dt)};
  }
};

inline std::unique_ptr<Kinematics> makeKinematics(MotionModel model) {
  if (model == MotionModel::kHolonomic) {
    return std::make_unique<HolonomicKinematics>();
  }
  return std::make_unique<DifferentialDriveKinematics>();
}

}
