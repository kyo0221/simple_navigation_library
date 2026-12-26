#include "simple_navigation/control/pure_pursuit_controller.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "simple_navigation/core/math.hpp"
#include "simple_navigation/motion/limit.hpp"
#include "simple_navigation/path/path_utils.hpp"

namespace simple_navigation {

PurePursuitController::PurePursuitController(PurePursuitParams params)
    : params_(std::move(params)) {}

ControlResult PurePursuitController::compute(const ControlRequest& request) {
  ControlResult result;
  if (request.path.empty() || request.dt <= 0.0) {
    return result;
  }
  const Pose2D& goal = request.path.back();
  if (isGoalReached(request.pose, goal, request.velocity,
                    params_.goal_tolerance)) {
    result.status = Status::kSuccess;
    result.command =
        applyLimits({}, request.velocity, params_.limits, request.dt);
    result.goal_reached = true;
    result.lookahead_point = {goal.x, goal.y};
    return result;
  }
  if (distance(request.pose, goal) <= params_.goal_tolerance.xy) {
    if (!params_.rotate_to_goal) {
      result.status = Status::kSuccess;
      result.command =
          applyLimits({}, request.velocity, params_.limits, request.dt);
      result.lookahead_point = {goal.x, goal.y};
      return result;
    }
    Twist2D desired;
    desired.wz = std::clamp(angleDifference(goal.yaw, request.pose.yaw),
                            params_.limits.min_vel_theta,
                            params_.limits.max_vel_theta);
    result.status = Status::kSuccess;
    result.command =
        applyLimits(desired, request.velocity, params_.limits, request.dt);
    result.lookahead_point = {goal.x, goal.y};
    return result;
  }
  // Lookahead distance grows with speed within configured bounds.
  const PathProjection projection =
      projectOntoPath(request.path, {request.pose.x, request.pose.y});
  const double speed = std::abs(request.velocity.vx);
  const double lookahead =
      std::clamp(params_.lookahead_time * speed, params_.min_lookahead,
                 params_.max_lookahead);
  const Pose2D target = lookaheadPoint(request.path, projection, lookahead);
  // Differential drive follows the lookahead point via curvature.
  Twist2D desired;
  if (params_.motion_model == MotionModel::kDifferential) {
    const Point2D local =
        inverseTransformPoint(request.pose, {target.x, target.y});
    if (std::hypot(local.x, local.y) < kEpsilon) {
      result.status = Status::kSuccess;
      result.command =
          applyLimits({}, request.velocity, params_.limits, request.dt);
      result.lookahead_point = {target.x, target.y};
      return result;
    }
    if (local.x <= 0.0) {
      desired.vx = 0.0;
      desired.wz = local.y >= 0.0 ? params_.limits.max_vel_theta
                                  : params_.limits.min_vel_theta;
    } else {
      const double curvature =
          2.0 * local.y / (local.x * local.x + local.y * local.y);
      double vx = params_.limits.max_vel_x;
      if (std::abs(curvature) > kEpsilon) {
        vx = std::min(vx,
                      params_.limits.max_vel_theta / std::abs(curvature));
      }
      vx = std::max(vx, params_.limits.min_vel_x);
      desired.vx = vx;
      desired.wz = vx * curvature;
    }
  } else {
    // Holonomic drive moves directly toward the lookahead point.
    const double c = std::cos(request.pose.yaw);
    const double s = std::sin(request.pose.yaw);
    const double dx = target.x - request.pose.x;
    const double dy = target.y - request.pose.y;
    const double body_x = c * dx + s * dy;
    const double body_y = -s * dx + c * dy;
    const double time = std::max(params_.lookahead_time, kEpsilon);
    desired.vx = body_x / time;
    desired.vy = body_y / time;
  }
  result.status = Status::kSuccess;
  result.command =
      applyLimits(desired, request.velocity, params_.limits, request.dt);
  result.lookahead_point = {target.x, target.y};
  return result;
}

}
