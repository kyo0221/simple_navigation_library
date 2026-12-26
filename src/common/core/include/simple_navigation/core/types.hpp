#pragma once

#include <vector>

namespace simple_navigation {

struct Point2D {
  double x{};
  double y{};
};

struct Pose2D {
  double x{};
  double y{};
  double yaw{};
};

struct Twist2D {
  double vx{};
  double vy{};
  double wz{};
};

struct Footprint {
  std::vector<Point2D> points;
};

using Path = std::vector<Pose2D>;

struct TrajectoryPoint {
  Pose2D pose;
  Twist2D velocity;
  double time{};
};

using Trajectory = std::vector<TrajectoryPoint>;

}
