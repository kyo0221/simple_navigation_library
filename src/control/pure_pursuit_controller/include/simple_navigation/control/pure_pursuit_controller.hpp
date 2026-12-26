#pragma once

#include "simple_navigation/control/controller.hpp"
#include "simple_navigation/core/goal.hpp"
#include "simple_navigation/motion/kinematic_limits.hpp"
#include "simple_navigation/motion/kinematics.hpp"

namespace simple_navigation {

struct PurePursuitParams {
  MotionModel motion_model{MotionModel::kDifferential};
  double min_lookahead{0.3};
  double max_lookahead{1.0};
  double lookahead_time{1.0};
  KinematicLimits limits;
  GoalTolerance goal_tolerance;
  bool rotate_to_goal{true};
};

class PurePursuitController final : public Controller {
 public:
  explicit PurePursuitController(PurePursuitParams params = {});

  ControlResult compute(const ControlRequest& request) override;

 private:
  PurePursuitParams params_;
};

}
