snl_add_library(snl_dwa_planner dwa_planner
  SOURCES src/dwa_planner.cpp
  DEPENDS
    simple_navigation::planning_core
    simple_navigation::path
    simple_navigation::motion
    simple_navigation::collision_checker)
snl_install(snl_dwa_planner)
