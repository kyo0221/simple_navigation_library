#include "simple_navigation/planning/dijkstra_planner.hpp"

#include <algorithm>
#include <cstddef>
#include <limits>
#include <queue>
#include <vector>

#include "simple_navigation/planning/grid_search.hpp"

namespace simple_navigation {
namespace {

struct Node {
  GridIndex index;
  double f;
};

struct NodeCompare {
  bool operator()(const Node& a, const Node& b) const {
    if (a.f != b.f) {
      return a.f > b.f;
    }
    if (a.index.y != b.index.y) {
      return a.index.y > b.index.y;
    }
    return a.index.x > b.index.x;
  }
};

}

DijkstraPlanner::DijkstraPlanner(DijkstraParams params) : params_(params) {}

PlanResult DijkstraPlanner::plan(const PlanRequest& request) {
  PlanResult result;
  const Costmap2D& costmap = request.costmap;
  if (costmap.width() <= 0 || costmap.height() <= 0 ||
      costmap.data().empty()) {
    return result;
  }
  const GridIndex start =
      costmap.worldToGrid({request.start.x, request.start.y});
  const GridIndex goal = costmap.worldToGrid({request.goal.x, request.goal.y});
  if (!costmap.inBounds(start) || !costmap.inBounds(goal) ||
      !costmap.isTraversable(start) || !costmap.isTraversable(goal)) {
    return result;
  }
  if (start == goal) {
    result.status = Status::kSuccess;
    result.path.push_back(request.goal);
    return result;
  }
  const std::size_t total = static_cast<std::size_t>(costmap.width()) *
                            static_cast<std::size_t>(costmap.height());
  std::vector<double> g_score(total, std::numeric_limits<double>::infinity());
  std::vector<int> came_from(total, -1);
  std::vector<bool> closed(total, false);
  // Uniform-cost search orders the open list by g only.
  std::priority_queue<Node, std::vector<Node>, NodeCompare> open;
  const std::size_t start_index = costmap.toIndex(start);
  g_score[start_index] = 0.0;
  open.push({start, 0.0});
  int expanded = 0;
  while (!open.empty()) {
    if (expanded >= params_.max_iterations) {
      result.status = Status::kTimeout;
      result.expanded_nodes = expanded;
      return result;
    }
    const Node current = open.top();
    open.pop();
    const std::size_t current_index = costmap.toIndex(current.index);
    if (closed[current_index]) {
      continue;
    }
    closed[current_index] = true;
    ++expanded;
    if (current.index == goal) {
      break;
    }
    const NeighborList list = neighbors(current.index, params_.allow_diagonal);
    for (std::size_t i = 0; i < list.size; ++i) {
      const GridIndex next = list.items[i];
      if (!costmap.inBounds(next) || !costmap.isTraversable(next)) {
        continue;
      }
      if (params_.prevent_corner_cutting &&
          isCornerCutting(costmap, current.index, next)) {
        continue;
      }
      const std::size_t next_index = costmap.toIndex(next);
      if (closed[next_index]) {
        continue;
      }
      const double tentative =
          g_score[current_index] +
          traversalCost(costmap, current.index, next, params_.cost_weight);
      if (tentative + kEpsilon < g_score[next_index]) {
        g_score[next_index] = tentative;
        came_from[next_index] = static_cast<int>(current_index);
        open.push({next, tentative});
      }
    }
  }
  const std::size_t goal_index = costmap.toIndex(goal);
  if (came_from[goal_index] == -1) {
    result.status = Status::kNoPath;
    result.expanded_nodes = expanded;
    return result;
  }
  std::vector<GridIndex> indices;
  std::size_t index = goal_index;
  while (index != start_index) {
    indices.push_back(costmap.fromIndex(index));
    index = static_cast<std::size_t>(came_from[index]);
    if (indices.size() > total) {
      result.status = Status::kNoPath;
      return result;
    }
  }
  indices.push_back(start);
  std::reverse(indices.begin(), indices.end());
  result.status = Status::kSuccess;
  result.path = pathFromGridPath(indices, costmap, request.goal.yaw);
  result.cost = g_score[goal_index];
  result.expanded_nodes = expanded;
  return result;
}

}
