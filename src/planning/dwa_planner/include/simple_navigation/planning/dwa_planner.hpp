#pragma once

#include <memory>

#include "simple_navigation/core/goal.hpp"
#include "simple_navigation/core/types.hpp"
#include "simple_navigation/map/collision_checker.hpp"
#include "simple_navigation/motion/kinematic_limits.hpp"
#include "simple_navigation/motion/kinematics.hpp"
#include "simple_navigation/planning/local_planner.hpp"

namespace simple_navigation {

struct DwaSampling {
  int vx_samples{10};
  int vy_samples{1};
  int vtheta_samples{20};
  double sim_time{1.5};
  double sim_step{0.1};
};

struct DwaWeights {
  double heading{1.0};
  double clearance{1.0};
  double velocity{1.0};
  double path{1.0};
  double goal{1.0};
};

struct DwaParams {
  MotionModel motion_model{MotionModel::kDifferential};
  KinematicLimits limits;
  Footprint footprint;
  DwaSampling sampling;
  DwaWeights weights;
  GoalTolerance goal_tolerance;
};

class DwaPlanner final : public LocalPlanner {
 public:
  explicit DwaPlanner(DwaParams params = {});

  LocalPlanResult compute(const LocalPlanRequest& request) override;

 private:
  DwaParams params_;
  CollisionChecker collision_checker_;
  std::unique_ptr<Kinematics> kinematics_;
};

}
