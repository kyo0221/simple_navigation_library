#pragma once

#include "simple_navigation/planning/types.hpp"

namespace simple_navigation {

class LocalPlanner {
 public:
  virtual ~LocalPlanner() = default;
  virtual LocalPlanResult compute(const LocalPlanRequest& request) = 0;
  virtual void reset() {}
};

}
