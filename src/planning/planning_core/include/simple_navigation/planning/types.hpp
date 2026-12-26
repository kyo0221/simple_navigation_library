#pragma once

#include "simple_navigation/core/status.hpp"
#include "simple_navigation/core/types.hpp"
#include "simple_navigation/map/costmap_2d.hpp"

namespace simple_navigation {

struct PlanRequest {
  Pose2D start;
  Pose2D goal;
  const Costmap2D& costmap;
};

struct PlanResult {
  Status status{Status::kInvalidInput};
  Path path;
  double cost{};
  int expanded_nodes{};
};

struct LocalPlanRequest {
  Pose2D pose;
  Twist2D velocity;
  const Path& path;
  const Costmap2D& costmap;
  double dt{};
};

struct LocalPlanResult {
  Status status{Status::kInvalidInput};
  Twist2D command;
  Trajectory trajectory;
  double score{};
  bool goal_reached{};
};

}
