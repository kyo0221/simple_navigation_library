#pragma once

#include "simple_navigation/planning/global_planner.hpp"

namespace simple_navigation {

struct AStarParams {
  double heuristic_weight{1.0};
  bool allow_diagonal{true};
  bool prevent_corner_cutting{true};
  double cost_weight{1.0};
  int max_iterations{1000000};
};

class AStarPlanner final : public GlobalPlanner {
 public:
  explicit AStarPlanner(AStarParams params = {});

  PlanResult plan(const PlanRequest& request) override;

 private:
  AStarParams params_;
};

}
