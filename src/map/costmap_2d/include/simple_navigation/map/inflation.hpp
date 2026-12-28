#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "simple_navigation/core/math.hpp"
#include "simple_navigation/map/costmap_2d.hpp"

namespace simple_navigation {

struct InflationParams {
  double inflation_radius{0.5};
  double inscribed_radius{0.2};
  double cost_scaling{10.0};
};

// Expand lethal cells with an exponential cost falloff.
inline Costmap2D inflate(const Costmap2D& costmap,
                         const InflationParams& params) {
  Costmap2D output = costmap;
  const double resolution = costmap.resolution();
  const int radius_cells = static_cast<int>(
      std::ceil(params.inflation_radius / std::max(resolution, kEpsilon)));
  for (int y = 0; y < costmap.height(); ++y) {
    for (int x = 0; x < costmap.width(); ++x) {
      const GridIndex source{x, y};
      if (!costmap.isLethal(source)) {
        continue;
      }
      for (int dy = -radius_cells; dy <= radius_cells; ++dy) {
        for (int dx = -radius_cells; dx <= radius_cells; ++dx) {
          const GridIndex target{x + dx, y + dy};
          if (!costmap.inBounds(target)) {
            continue;
          }
          const double dist =
              std::hypot(static_cast<double>(dx), static_cast<double>(dy)) *
              resolution;
          if (dist > params.inflation_radius) {
            continue;
          }
          std::int8_t value = Costmap2D::kLethal;
          if (dist > params.inscribed_radius) {
            const double ratio = std::exp(-params.cost_scaling *
                                          (dist - params.inscribed_radius));
            value =
                static_cast<std::int8_t>(std::clamp(ratio * 100.0, 1.0, 99.0));
          }
          if (value > output.cost(target)) {
            output.cost(target) = value;
          }
        }
      }
    }
  }
  return output;
}

}
