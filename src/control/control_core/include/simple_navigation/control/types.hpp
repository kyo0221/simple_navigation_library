#pragma once

#include "simple_navigation/core/status.hpp"
#include "simple_navigation/core/types.hpp"

namespace simple_navigation {

struct ControlRequest {
  Pose2D pose;
  Twist2D velocity;
  const Path& path;
  double dt{};
};

struct ControlResult {
  Status status{Status::kInvalidInput};
  Twist2D command;
  bool goal_reached{};
  Point2D lookahead_point;
};

}
