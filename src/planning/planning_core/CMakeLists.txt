snl_add_interface_library(snl_planning_core planning_core
  DEPENDS simple_navigation::core simple_navigation::costmap_2d)
snl_install(snl_planning_core)
