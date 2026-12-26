#pragma once

#include "simple_navigation/control/types.hpp"

namespace simple_navigation {

class Controller {
 public:
  virtual ~Controller() = default;
  virtual ControlResult compute(const ControlRequest& request) = 0;
  virtual void reset() {}
};

}
