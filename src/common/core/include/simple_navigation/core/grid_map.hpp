#pragma once

#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

#include "simple_navigation/core/types.hpp"

namespace simple_navigation {

struct GridIndex {
  int x{};
  int y{};
};

inline bool operator==(const GridIndex& a, const GridIndex& b) {
  return a.x == b.x && a.y == b.y;
}

inline bool operator!=(const GridIndex& a, const GridIndex& b) {
  return !(a == b);
}

template <typename T>
class GridMap {
 public:
  GridMap(int width, int height, double resolution, Point2D origin,
          std::vector<T> data)
      : width_(width),
        height_(height),
        resolution_(resolution),
        origin_(origin),
        data_(std::move(data)) {}

  int width() const { return width_; }
  int height() const { return height_; }
  double resolution() const { return resolution_; }
  const Point2D& origin() const { return origin_; }
  const std::vector<T>& data() const { return data_; }
  std::vector<T>& data() { return data_; }

  bool inBounds(GridIndex index) const {
    return index.x >= 0 && index.x < width_ && index.y >= 0 &&
           index.y < height_;
  }

  std::size_t toIndex(GridIndex index) const {
    return static_cast<std::size_t>(index.y) *
               static_cast<std::size_t>(width_) +
           static_cast<std::size_t>(index.x);
  }

  GridIndex fromIndex(std::size_t index) const {
    return {static_cast<int>(index % static_cast<std::size_t>(width_)),
            static_cast<int>(index / static_cast<std::size_t>(width_))};
  }

  const T& at(GridIndex index) const { return data_[toIndex(index)]; }
  T& at(GridIndex index) { return data_[toIndex(index)]; }

  Point2D gridToWorld(GridIndex index) const {
    return {origin_.x + (static_cast<double>(index.x) + 0.5) * resolution_,
            origin_.y + (static_cast<double>(index.y) + 0.5) * resolution_};
  }

  GridIndex worldToGrid(Point2D point) const {
    return {static_cast<int>(std::floor((point.x - origin_.x) / resolution_)),
            static_cast<int>(std::floor((point.y - origin_.y) / resolution_))};
  }

 private:
  int width_;
  int height_;
  double resolution_;
  Point2D origin_;
  std::vector<T> data_;
};

}
