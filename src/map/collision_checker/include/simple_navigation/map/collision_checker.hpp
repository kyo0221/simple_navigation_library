#pragma once

#include <algorithm>
#include <cstddef>
#include <limits>
#include <utility>
#include <vector>

#include "simple_navigation/core/math.hpp"
#include "simple_navigation/core/types.hpp"
#include "simple_navigation/map/costmap_2d.hpp"

namespace simple_navigation {

inline bool pointInPolygon(const Point2D& point,
                           const std::vector<Point2D>& polygon) {
  if (polygon.size() < 3) {
    return false;
  }
  bool inside = false;
  for (std::size_t i = 0, j = polygon.size() - 1; i < polygon.size();
       j = i++) {
    const Point2D& a = polygon[i];
    const Point2D& b = polygon[j];
    const bool intersects =
        ((a.y > point.y) != (b.y > point.y)) &&
        (point.x < (b.x - a.x) * (point.y - a.y) / (b.y - a.y) + a.x);
    if (intersects) {
      inside = !inside;
    }
  }
  return inside;
}

class CollisionChecker {
 public:
  explicit CollisionChecker(Footprint footprint)
      : footprint_(std::move(footprint)) {}

  // Test the footprint polygon against lethal costmap cells.
  bool isCollisionFree(const Costmap2D& costmap, const Pose2D& pose) const {
    const GridIndex center = costmap.worldToGrid({pose.x, pose.y});
    if (!costmap.inBounds(center) || !costmap.isTraversable(center)) {
      return false;
    }
    if (footprint_.points.size() < 3) {
      for (const Point2D& point : footprint_.points) {
        const Point2D world = transformPoint(pose, point);
        const GridIndex index = costmap.worldToGrid(world);
        if (!costmap.inBounds(index) || !costmap.isTraversable(index)) {
          return false;
        }
      }
      return true;
    }
    std::vector<Point2D> world_footprint;
    world_footprint.reserve(footprint_.points.size());
    double min_x = std::numeric_limits<double>::infinity();
    double min_y = std::numeric_limits<double>::infinity();
    double max_x = -std::numeric_limits<double>::infinity();
    double max_y = -std::numeric_limits<double>::infinity();
    for (const Point2D& point : footprint_.points) {
      const Point2D world = transformPoint(pose, point);
      world_footprint.push_back(world);
      min_x = std::min(min_x, world.x);
      min_y = std::min(min_y, world.y);
      max_x = std::max(max_x, world.x);
      max_y = std::max(max_y, world.y);
    }
    for (const Point2D& world : world_footprint) {
      const GridIndex index = costmap.worldToGrid(world);
      if (!costmap.inBounds(index) || !costmap.isTraversable(index)) {
        return false;
      }
    }
    const GridIndex min_index = costmap.worldToGrid({min_x, min_y});
    const GridIndex max_index = costmap.worldToGrid({max_x, max_y});
    for (int y = min_index.y; y <= max_index.y; ++y) {
      for (int x = min_index.x; x <= max_index.x; ++x) {
        const GridIndex index{x, y};
        if (!costmap.inBounds(index)) {
          return false;
        }
        if (costmap.isLethal(index) &&
            pointInPolygon(costmap.gridToWorld(index), world_footprint)) {
          return false;
        }
      }
    }
    return true;
  }

  bool isCollisionFree(const Costmap2D& costmap,
                       const Trajectory& trajectory) const {
    for (const TrajectoryPoint& point : trajectory) {
      if (!isCollisionFree(costmap, point.pose)) {
        return false;
      }
    }
    return true;
  }

 private:
  Footprint footprint_;
};

}
