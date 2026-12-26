snl_add_library(snl_astar_planner astar_planner
  SOURCES src/astar_planner.cpp
  DEPENDS simple_navigation::planning_core)
snl_install(snl_astar_planner)
