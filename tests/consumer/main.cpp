#include <cstdint>
#include <vector>

#include "simple_navigation/control/pure_pursuit_controller.hpp"
#include "simple_navigation/planning/astar_planner.hpp"
#include "simple_navigation/planning/dijkstra_planner.hpp"
#include "simple_navigation/planning/dwa_planner.hpp"

int main() {
  using namespace simple_navigation;
  const Costmap2D costmap(5, 5, 1.0, {0.0, 0.0},
                          std::vector<std::int8_t>(25, 0));
  const PlanRequest request{{0.5, 0.5, 0.0}, {4.5, 4.5, 0.0}, costmap};
  AStarPlanner astar;
  if (astar.plan(request).status != Status::kSuccess) {
    return 1;
  }
  DijkstraPlanner dijkstra;
  if (dijkstra.plan(request).status != Status::kSuccess) {
    return 1;
  }
  DwaPlanner dwa;
  PurePursuitController pure_pursuit;
  (void)dwa;
  (void)pure_pursuit;
  return 0;
}
