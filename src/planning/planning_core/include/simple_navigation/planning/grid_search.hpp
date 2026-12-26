#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <vector>

#include "simple_navigation/core/math.hpp"
#include "simple_navigation/map/costmap_2d.hpp"
#include "simple_navigation/planning/types.hpp"

namespace simple_navigation {

struct NeighborList {
  std::array<GridIndex, 8> items{};
  std::size_t size{};
};

inline NeighborList neighbors(GridIndex index, bool allow_diagonal) {
  NeighborList list;
  list.items[list.size++] = {index.x + 1, index.y};
  list.items[list.size++] = {index.x - 1, index.y};
  list.items[list.size++] = {index.x, index.y + 1};
  list.items[list.size++] = {index.x, index.y - 1};
  if (allow_diagonal) {
    list.items[list.size++] = {index.x + 1, index.y + 1};
    list.items[list.size++] = {index.x + 1, index.y - 1};
    list.items[list.size++] = {index.x - 1, index.y + 1};
    list.items[list.size++] = {index.x - 1, index.y - 1};
  }
  return list;
}

// Diagonal moves cannot cut through blocked corner cells.
inline bool isCornerCutting(const Costmap2D& costmap, GridIndex from,
                            GridIndex to) {
  const int dx = to.x - from.x;
  const int dy = to.y - from.y;
  if (dx == 0 || dy == 0) {
    return false;
  }
  const GridIndex a{from.x + dx, from.y};
  const GridIndex b{from.x, from.y + dy};
  if (!costmap.inBounds(a) || !costmap.inBounds(b)) {
    return true;
  }
  return !costmap.isTraversable(a) || !costmap.isTraversable(b);
}

inline double traversalCost(const Costmap2D& costmap, GridIndex from,
                            GridIndex to, double cost_weight) {
  const double dx = static_cast<double>(to.x - from.x);
  const double dy = static_cast<double>(to.y - from.y);
  const double base = std::hypot(dx, dy);
  const int value = std::max(0, static_cast<int>(costmap.cost(to)));
  return base * (1.0 + cost_weight * static_cast<double>(value) / 100.0);
}

inline Path pathFromGridPath(const std::vector<GridIndex>& indices,
                             const Costmap2D& costmap, double goal_yaw) {
  Path path;
  path.reserve(indices.size());
  for (std::size_t i = 0; i < indices.size(); ++i) {
    const Point2D point = costmap.gridToWorld(indices[i]);
    double yaw = goal_yaw;
    if (i + 1 < indices.size()) {
      const Point2D next = costmap.gridToWorld(indices[i + 1]);
      yaw = std::atan2(next.y - point.y, next.x - point.x);
    }
    path.push_back({point.x, point.y, yaw});
  }
  return path;
}

}
