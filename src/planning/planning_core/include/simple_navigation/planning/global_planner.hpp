#pragma once

#include "simple_navigation/planning/types.hpp"

namespace simple_navigation {

class GlobalPlanner {
 public:
  virtual ~GlobalPlanner() = default;
  virtual PlanResult plan(const PlanRequest& request) = 0;
  virtual void reset() {}
};

}
