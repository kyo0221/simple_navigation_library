#pragma once

#include <cmath>

#include "simple_navigation/core/types.hpp"

namespace simple_navigation {

constexpr double kPi = 3.14159265358979323846;
constexpr double kEpsilon = 1e-9;

// Normalize an angle to [-pi, pi].
inline double normalizeAngle(double angle) {
  while (angle > kPi) {
    angle -= 2.0 * kPi;
  }
  while (angle < -kPi) {
    angle += 2.0 * kPi;
  }
  return angle;
}

inline double angleDifference(double a, double b) {
  return normalizeAngle(a - b);
}

inline double distance(const Point2D& a, const Point2D& b) {
  return std::hypot(a.x - b.x, a.y - b.y);
}

inline double distance(const Pose2D& a, const Pose2D& b) {
  return std::hypot(a.x - b.x, a.y - b.y);
}

inline Point2D transformPoint(const Pose2D& pose, const Point2D& point) {
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  return {pose.x + c * point.x - s * point.y,
          pose.y + s * point.x + c * point.y};
}

inline Point2D inverseTransformPoint(const Pose2D& pose, const Point2D& point) {
  const double c = std::cos(pose.yaw);
  const double s = std::sin(pose.yaw);
  const double dx = point.x - pose.x;
  const double dy = point.y - pose.y;
  return {c * dx + s * dy, -s * dx + c * dy};
}

}
