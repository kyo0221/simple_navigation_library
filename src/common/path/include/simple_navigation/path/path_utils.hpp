#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

#include "simple_navigation/core/math.hpp"
#include "simple_navigation/core/types.hpp"

namespace simple_navigation {

struct PathProjection {
  std::size_t segment_index{};
  double segment_ratio{};
  Point2D point;
  double distance{std::numeric_limits<double>::infinity()};
  double arc_length{};
};

inline double pathLength(const Path& path) {
  double length = 0.0;
  for (std::size_t i = 1; i < path.size(); ++i) {
    length += distance(path[i - 1], path[i]);
  }
  return length;
}

// Project a point onto the closest path segment.
inline PathProjection projectOntoPath(const Path& path, const Point2D& point) {
  PathProjection best;
  if (path.empty()) {
    return best;
  }
  if (path.size() == 1) {
    best.point = {path[0].x, path[0].y};
    best.distance = distance(point, best.point);
    return best;
  }
  double accumulated = 0.0;
  for (std::size_t i = 1; i < path.size(); ++i) {
    const Point2D a{path[i - 1].x, path[i - 1].y};
    const Point2D b{path[i].x, path[i].y};
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double length_sq = dx * dx + dy * dy;
    double t = 0.0;
    if (length_sq > kEpsilon) {
      t = ((point.x - a.x) * dx + (point.y - a.y) * dy) / length_sq;
      t = std::clamp(t, 0.0, 1.0);
    }
    const Point2D projected{a.x + t * dx, a.y + t * dy};
    const double d = distance(point, projected);
    if (d < best.distance) {
      best.segment_index = i - 1;
      best.segment_ratio = t;
      best.point = projected;
      best.distance = d;
      best.arc_length = accumulated + t * std::sqrt(length_sq);
    }
    accumulated += std::sqrt(length_sq);
  }
  return best;
}

inline Pose2D poseAtDistance(const Path& path, double distance_along) {
  if (path.empty()) {
    return {};
  }
  if (path.size() == 1 || distance_along <= 0.0) {
    return path.front();
  }
  double accumulated = 0.0;
  for (std::size_t i = 1; i < path.size(); ++i) {
    const double segment = distance(path[i - 1], path[i]);
    if (segment <= kEpsilon) {
      continue;
    }
    if (accumulated + segment >= distance_along) {
      const double t = (distance_along - accumulated) / segment;
      Pose2D pose;
      pose.x = path[i - 1].x + t * (path[i].x - path[i - 1].x);
      pose.y = path[i - 1].y + t * (path[i].y - path[i - 1].y);
      pose.yaw = normalizeAngle(
          path[i - 1].yaw + t * angleDifference(path[i].yaw, path[i - 1].yaw));
      return pose;
    }
    accumulated += segment;
  }
  return path.back();
}

inline Pose2D lookaheadPoint(const Path& path, const PathProjection& projection,
                             double lookahead_distance) {
  return poseAtDistance(path, projection.arc_length + lookahead_distance);
}

inline double distanceToPath(const Path& path, const Point2D& point) {
  return projectOntoPath(path, point).distance;
}

}
