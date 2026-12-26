#pragma once

#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include "simple_navigation/core/grid_map.hpp"
#include "simple_navigation/core/types.hpp"

namespace simple_navigation {

class Costmap2D {
 public:
  static constexpr std::int8_t kFree = 0;
  static constexpr std::int8_t kLethal = 100;
  static constexpr std::int8_t kUnknown = -1;

  Costmap2D(int width, int height, double resolution, Point2D origin,
            std::vector<std::int8_t> data)
      : grid_(width, height, resolution, origin, std::move(data)) {}

  int width() const { return grid_.width(); }
  int height() const { return grid_.height(); }
  double resolution() const { return grid_.resolution(); }
  const Point2D& origin() const { return grid_.origin(); }

  bool inBounds(GridIndex index) const { return grid_.inBounds(index); }
  std::size_t toIndex(GridIndex index) const { return grid_.toIndex(index); }
  GridIndex fromIndex(std::size_t index) const {
    return grid_.fromIndex(index);
  }

  const std::vector<std::int8_t>& data() const { return grid_.data(); }
  std::vector<std::int8_t>& data() { return grid_.data(); }

  std::int8_t cost(GridIndex index) const { return grid_.at(index); }
  std::int8_t& cost(GridIndex index) { return grid_.at(index); }

  bool isLethal(GridIndex index) const {
    const std::int8_t value = cost(index);
    return value == kUnknown || value >= kLethal;
  }

  bool isTraversable(GridIndex index) const { return !isLethal(index); }

  Point2D gridToWorld(GridIndex index) const {
    return grid_.gridToWorld(index);
  }
  GridIndex worldToGrid(Point2D point) const {
    return grid_.worldToGrid(point);
  }

  const GridMap<std::int8_t>& grid() const { return grid_; }
  GridMap<std::int8_t>& grid() { return grid_; }

 private:
  GridMap<std::int8_t> grid_;
};

}
