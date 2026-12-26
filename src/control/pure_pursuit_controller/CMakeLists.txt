snl_add_library(snl_pure_pursuit_controller pure_pursuit_controller
  SOURCES src/pure_pursuit_controller.cpp
  DEPENDS
    simple_navigation::control_core
    simple_navigation::path
    simple_navigation::motion)
snl_install(snl_pure_pursuit_controller)
