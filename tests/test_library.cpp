#include <cmath>
#include <cstdint>
#include <iostream>
#include <utility>
#include <vector>

#include "simple_navigation/control/pure_pursuit_controller.hpp"
#include "simple_navigation/core/goal.hpp"
#include "simple_navigation/core/grid_map.hpp"
#include "simple_navigation/core/math.hpp"
#include "simple_navigation/map/collision_checker.hpp"
#include "simple_navigation/map/costmap_2d.hpp"
#include "simple_navigation/map/inflation.hpp"
#include "simple_navigation/motion/kinematics.hpp"
#include "simple_navigation/motion/limit.hpp"
#include "simple_navigation/path/path_utils.hpp"
#include "simple_navigation/planning/astar_planner.hpp"
#include "simple_navigation/planning/dijkstra_planner.hpp"
#include "simple_navigation/planning/dwa_planner.hpp"

using namespace simple_navigation;

int failures = 0;

void check(bool condition, const char* message) {
  if (!condition) {
    std::cerr << "FAIL: " << message << "\n";
    ++failures;
  }
}

Costmap2D makeCostmap(int width, int height, double resolution, Point2D origin,
                      std::vector<std::int8_t> data) {
  return Costmap2D(width, height, resolution, origin, std::move(data));
}

int main() {
  check(std::abs(normalizeAngle(3.0 * kPi) - kPi) < 1e-9, "normalizeAngle");
  check(std::abs(angleDifference(0.1, -0.1) - 0.2) < 1e-9,
        "angleDifference");

  GridMap<int> grid(10, 10, 1.0, {0.0, 0.0}, std::vector<int>(100, 0));
  check(grid.worldToGrid({1.5, 2.5}) == GridIndex{1, 2}, "worldToGrid");
  check(std::abs(grid.gridToWorld({1, 2}).x - 1.5) < 1e-9, "gridToWorld");

  Path path{{0.0, 0.0, 0.0}, {2.0, 0.0, 0.0}, {2.0, 2.0, kPi / 2.0}};
  check(std::abs(pathLength(path) - 4.0) < 1e-9, "pathLength");
  const PathProjection projection = projectOntoPath(path, {1.0, 1.0});
  check(std::abs(projection.distance - 1.0) < 1e-9, "projectOntoPath");
  const Pose2D look = lookaheadPoint(path, projection, 0.5);
  check(look.x >= 1.0, "lookaheadPoint");

  DifferentialDriveKinematics differential;
  Pose2D pose = differential.propagate({0.0, 0.0, 0.0}, {1.0, 0.0, 0.0}, 1.0);
  check(std::abs(pose.x - 1.0) < 1e-9 && std::abs(pose.y) < 1e-9,
        "differential forward");
  pose = differential.propagate({0.0, 0.0, 0.0}, {1.0, 0.0, kPi / 2.0}, 1.0);
  check(pose.x > 0.0 && pose.y > 0.0, "differential turn");
  HolonomicKinematics holonomic;
  pose = holonomic.propagate({0.0, 0.0, 0.0}, {1.0, 1.0, 0.0}, 1.0);
  check(std::abs(pose.x - 1.0) < 1e-9 && std::abs(pose.y - 1.0) < 1e-9,
        "holonomic forward");

  KinematicLimits limits;
  limits.max_vel_x = 1.0;
  limits.max_accel_x = 1.0;
  limits.max_vel_theta = 1.0;
  limits.max_accel_theta = 1.0;
  const Twist2D limited =
      applyLimits({1.0, 0.0, 1.0}, {0.0, 0.0, 0.0}, limits, 0.1);
  check(limited.vx <= 0.1 + 1e-9 && limited.wz <= 0.1 + 1e-9,
        "applyLimits");

  std::vector<std::int8_t> data(100, 0);
  data[5 * 10 + 5] = Costmap2D::kLethal;
  const Costmap2D costmap = makeCostmap(10, 10, 1.0, {0.0, 0.0}, data);
  InflationParams inflation_params;
  inflation_params.inflation_radius = 2.0;
  inflation_params.inscribed_radius = 0.5;
  inflation_params.cost_scaling = 1.0;
  const Costmap2D inflated = inflate(costmap, inflation_params);
  check(inflated.cost({6, 5}) > 0, "inflate");
  check(inflated.cost({5, 5}) == Costmap2D::kLethal, "inflate lethal");

  Footprint footprint{{{0.4, 0.4}, {0.4, -0.4}, {-0.4, -0.4}, {-0.4, 0.4}}};
  const CollisionChecker checker(footprint);
  check(checker.isCollisionFree(costmap, {1.5, 1.5, 0.0}),
        "collision free");
  check(!checker.isCollisionFree(costmap, {5.5, 5.5, 0.0}),
        "collision detected");

  std::vector<std::int8_t> free_data(100, 0);
  const Costmap2D free_map =
      makeCostmap(10, 10, 1.0, {0.0, 0.0}, free_data);
  AStarPlanner astar;
  const PlanRequest plan_request{
      {1.5, 1.5, 0.0}, {8.5, 8.5, 0.0}, free_map};
  const PlanResult astar_result = astar.plan(plan_request);
  check(astar_result.status == Status::kSuccess, "astar success");
  check(!astar_result.path.empty(), "astar path");
  check(distance(astar_result.path.front(), Pose2D{1.5, 1.5, 0.0}) < 1e-9,
        "astar start");
  check(distance(astar_result.path.back(), Pose2D{8.5, 8.5, 0.0}) < 1e-9,
        "astar goal");

  DijkstraPlanner dijkstra;
  const PlanResult dijkstra_result = dijkstra.plan(plan_request);
  check(dijkstra_result.status == Status::kSuccess, "dijkstra success");
  check(std::abs(dijkstra_result.cost - astar_result.cost) < 1e-6,
        "astar dijkstra cost");

  Path straight{{1.5, 1.5, 0.0}, {8.5, 1.5, 0.0}};
  PurePursuitController pure_pursuit;
  const ControlResult control_result = pure_pursuit.compute(
      {{1.5, 1.5, 0.0}, {0.0, 0.0, 0.0}, straight, 0.1});
  check(control_result.status == Status::kSuccess, "pure pursuit success");
  check(control_result.command.vx > 0.0, "pure pursuit forward");
  check(std::abs(control_result.command.wz) < 0.1, "pure pursuit straight");
  const ControlResult goal_result = pure_pursuit.compute(
      {{8.5, 1.5, 0.0}, {0.0, 0.0, 0.0}, straight, 0.1});
  check(goal_result.goal_reached, "pure pursuit goal");

  PurePursuitParams holonomic_params;
  holonomic_params.motion_model = MotionModel::kHolonomic;
  holonomic_params.limits.max_vel_y = 1.0;
  holonomic_params.limits.max_accel_y = 1.0;
  PurePursuitController holonomic_pure_pursuit(holonomic_params);
  Path offset_path{{1.5, 1.5, 0.0}, {1.5, 3.5, 0.0}};
  const ControlResult holonomic_result = holonomic_pure_pursuit.compute(
      {{1.5, 1.5, 0.0}, {0.0, 0.0, 0.0}, offset_path, 0.1});
  check(holonomic_result.command.vy > 0.0, "holonomic pure pursuit");

  DwaParams dwa_params;
  dwa_params.limits.max_vel_x = 1.0;
  dwa_params.limits.max_vel_theta = 1.0;
  dwa_params.limits.max_accel_x = 1.0;
  dwa_params.limits.max_accel_theta = 1.0;
  dwa_params.sampling.vx_samples = 5;
  dwa_params.sampling.vtheta_samples = 7;
  dwa_params.sampling.sim_time = 1.0;
  dwa_params.sampling.sim_step = 0.1;
  dwa_params.goal_tolerance.xy = 0.2;
  DwaPlanner dwa(dwa_params);
  Path dwa_path{{1.5, 1.5, 0.0}, {8.5, 1.5, 0.0}};
  const LocalPlanResult dwa_result = dwa.compute(
      {{1.5, 1.5, 0.0}, {0.0, 0.0, 0.0}, dwa_path, free_map, 0.1});
  check(dwa_result.status == Status::kSuccess, "dwa success");
  check(dwa_result.command.vx > 0.0, "dwa forward");
  check(!dwa_result.trajectory.empty(), "dwa trajectory");
  const LocalPlanResult dwa_goal = dwa.compute(
      {{8.5, 1.5, 0.0}, {0.0, 0.0, 0.0}, dwa_path, free_map, 0.1});
  check(dwa_goal.goal_reached, "dwa goal");

  DwaParams holonomic_dwa_params = dwa_params;
  holonomic_dwa_params.motion_model = MotionModel::kHolonomic;
  holonomic_dwa_params.limits.max_vel_y = 1.0;
  holonomic_dwa_params.limits.max_accel_y = 1.0;
  DwaPlanner holonomic_dwa(holonomic_dwa_params);
  Path holonomic_path{{1.5, 1.5, 0.0}, {1.5, 8.5, 0.0}};
  const LocalPlanResult holonomic_dwa_result = holonomic_dwa.compute(
      {{1.5, 1.5, 0.0}, {0.0, 0.0, 0.0}, holonomic_path, free_map, 0.1});
  check(holonomic_dwa_result.status == Status::kSuccess,
        "dwa holonomic success");
  check(holonomic_dwa_result.command.vy > 0.0, "dwa holonomic forward");

  return failures == 0 ? 0 : 1;
}
