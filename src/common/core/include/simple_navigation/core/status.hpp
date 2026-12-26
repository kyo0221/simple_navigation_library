#pragma once

namespace simple_navigation {

enum class Status {
  kSuccess,
  kInvalidInput,
  kNoPath,
  kCollision,
  kTimeout,
};

}
