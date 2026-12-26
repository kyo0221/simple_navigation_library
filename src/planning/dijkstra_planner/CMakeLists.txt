snl_add_library(snl_dijkstra_planner dijkstra_planner
  SOURCES src/dijkstra_planner.cpp
  DEPENDS simple_navigation::planning_core)
snl_install(snl_dijkstra_planner)
