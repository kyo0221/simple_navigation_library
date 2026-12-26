#pragma once

#include "simple_navigation/planning/global_planner.hpp"

namespace simple_navigation {

struct DijkstraParams {
  bool allow_diagonal{true};
  bool prevent_corner_cutting{true};
  double cost_weight{1.0};
  int max_iterations{1000000};
};

class DijkstraPlanner final : public GlobalPlanner {
 public:
  explicit DijkstraPlanner(DijkstraParams params = {});

  PlanResult plan(const PlanRequest& request) override;

 private:
  DijkstraParams params_;
};

}
