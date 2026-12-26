#include "simple_navigation/planning/dwa_planner.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

#include "simple_navigation/core/math.hpp"
#include "simple_navigation/motion/limit.hpp"
#include "simple_navigation/path/path_utils.hpp"

namespace simple_navigation {
namespace {

std::vector<double> sampleRange(double min, double max, int count) {
  if (count <= 0) {
    return {};
  }
  if (count == 1) {
    return {0.5 * (min + max)};
  }
  std::vector<double> values;
  values.reserve(static_cast<std::size_t>(count));
  const double step = (max - min) / static_cast<double>(count - 1);
  for (int i = 0; i < count; ++i) {
    values.push_back(min + step * static_cast<double>(i));
  }
  return values;
}

double clampValue(double value, double min, double max) {
  if (min > max) {
    return min;
  }
  return std::clamp(value, min, max);
}

}

DwaPlanner::DwaPlanner(DwaParams params)
    : params_(std::move(params)),
      collision_checker_(params_.footprint),
      kinematics_(makeKinematics(params_.motion_model)) {}

LocalPlanResult DwaPlanner::compute(const LocalPlanRequest& request) {
  LocalPlanResult result;
  if (request.dt <= 0.0 || request.path.empty() ||
      request.costmap.data().empty()) {
    return result;
  }
  const Pose2D& goal = request.path.back();
  if (isGoalReached(request.pose, goal, request.velocity,
                    params_.goal_tolerance)) {
    result.status = Status::kSuccess;
    result.command =
        applyLimits({}, request.velocity, params_.limits, request.dt);
    result.goal_reached = true;
    return result;
  }
  if (!collision_checker_.isCollisionFree(request.costmap, request.pose)) {
    result.status = Status::kCollision;
    result.command =
        applyLimits({}, request.velocity, params_.limits, request.dt);
    return result;
  }
  // Dynamic window is bounded by acceleration and velocity limits.
  const double dt = request.dt;
  double vx_low = std::max(params_.limits.min_vel_x,
                           request.velocity.vx - params_.limits.max_accel_x * dt);
  double vx_high = std::min(
      params_.limits.max_vel_x,
      request.velocity.vx + params_.limits.max_accel_x * dt);
  double vy_low = params_.motion_model == MotionModel::kHolonomic
                      ? std::max(params_.limits.min_vel_y,
                                 request.velocity.vy -
                                     params_.limits.max_accel_y * dt)
                      : 0.0;
  double vy_high = params_.motion_model == MotionModel::kHolonomic
                       ? std::min(params_.limits.max_vel_y,
                                  request.velocity.vy +
                                      params_.limits.max_accel_y * dt)
                       : 0.0;
  double wz_low = std::max(
      params_.limits.min_vel_theta,
      request.velocity.wz - params_.limits.max_accel_theta * dt);
  double wz_high = std::min(
      params_.limits.max_vel_theta,
      request.velocity.wz + params_.limits.max_accel_theta * dt);
  if (vx_low > vx_high) {
    vx_low = vx_high = clampValue(request.velocity.vx,
                                  params_.limits.min_vel_x,
                                  params_.limits.max_vel_x);
  }
  if (vy_low > vy_high) {
    vy_low = vy_high = params_.motion_model == MotionModel::kHolonomic
                           ? clampValue(request.velocity.vy,
                                        params_.limits.min_vel_y,
                                        params_.limits.max_vel_y)
                           : 0.0;
  }
  if (wz_low > wz_high) {
    wz_low = wz_high = clampValue(request.velocity.wz,
                                  params_.limits.min_vel_theta,
                                  params_.limits.max_vel_theta);
  }
  const std::vector<double> vx_samples =
      sampleRange(vx_low, vx_high, params_.sampling.vx_samples);
  const std::vector<double> vy_samples =
      params_.motion_model == MotionModel::kHolonomic
          ? sampleRange(vy_low, vy_high, params_.sampling.vy_samples)
          : std::vector<double>{0.0};
  const std::vector<double> wz_samples =
      sampleRange(wz_low, wz_high, params_.sampling.vtheta_samples);
  if (vx_samples.empty() || vy_samples.empty() || wz_samples.empty()) {
    return result;
  }
  const int steps = std::max(
      1, static_cast<int>(std::round(
             params_.sampling.sim_time /
             std::max(params_.sampling.sim_step, kEpsilon))));
  double best_score = -std::numeric_limits<double>::infinity();
  Twist2D best_command;
  Trajectory best_trajectory;
  double max_speed = std::max(
      params_.limits.max_vel_x,
      std::hypot(params_.limits.max_vel_x, params_.limits.max_vel_y));
  for (double vx : vx_samples) {
    for (double vy : vy_samples) {
      for (double wz : wz_samples) {
        const Twist2D candidate{vx, vy, wz};
        const Twist2D command =
            applyLimits(candidate, request.velocity, params_.limits, dt);
        Trajectory trajectory;
        trajectory.reserve(static_cast<std::size_t>(steps));
        Pose2D pose = request.pose;
        for (int i = 0; i < steps; ++i) {
          pose = kinematics_->propagate(pose, command,
                                        params_.sampling.sim_step);
          trajectory.push_back(
              {pose, command,
               static_cast<double>(i + 1) * params_.sampling.sim_step});
        }
        if (!collision_checker_.isCollisionFree(request.costmap, trajectory)) {
          continue;
        }
        // Weighted cost terms: heading, clearance, velocity, path, and goal.
        const Pose2D& end = trajectory.back().pose;
        const double goal_heading =
            std::atan2(goal.y - end.y, goal.x - end.x);
        const double heading_score =
            1.0 - std::abs(angleDifference(end.yaw, goal_heading)) / kPi;
        int max_cost = 0;
        for (const TrajectoryPoint& point : trajectory) {
          const GridIndex index = request.costmap.worldToGrid(
              {point.pose.x, point.pose.y});
          if (!request.costmap.inBounds(index)) {
            max_cost = 100;
            break;
          }
          max_cost = std::max(
              max_cost, static_cast<int>(request.costmap.cost(index)));
        }
        const double clearance_score =
            1.0 - static_cast<double>(std::max(0, max_cost)) / 100.0;
        const double speed = std::hypot(command.vx, command.vy);
        const double velocity_score =
            max_speed > kEpsilon ? std::clamp(speed / max_speed, 0.0, 1.0)
                                 : 0.0;
        const double path_distance =
            distanceToPath(request.path, {end.x, end.y});
        const double path_score = 1.0 / (1.0 + path_distance);
        const double goal_distance = distance(end, goal);
        const double goal_score = 1.0 / (1.0 + goal_distance);
        const double score = params_.weights.heading * heading_score +
                             params_.weights.clearance * clearance_score +
                             params_.weights.velocity * velocity_score +
                             params_.weights.path * path_score +
                             params_.weights.goal * goal_score;
        if (score > best_score) {
          best_score = score;
          best_command = command;
          best_trajectory = std::move(trajectory);
        }
      }
    }
  }
  if (best_trajectory.empty()) {
    result.status = Status::kCollision;
    result.command =
        applyLimits({}, request.velocity, params_.limits, request.dt);
    return result;
  }
  result.status = Status::kSuccess;
  result.command = best_command;
  result.trajectory = std::move(best_trajectory);
  result.score = best_score;
  return result;
}

}
