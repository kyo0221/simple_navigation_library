cmake_minimum_required(VERSION 3.16)
project(simple_navigation_library VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

include(CTest)
include(cmake/SNLHelpers.cmake)

add_subdirectory(src/common/core)
add_subdirectory(src/common/path)
add_subdirectory(src/common/motion)
add_subdirectory(src/map/costmap_2d)
add_subdirectory(src/map/collision_checker)
add_subdirectory(src/planning/planning_core)
add_subdirectory(src/planning/astar_planner)
add_subdirectory(src/planning/dijkstra_planner)
add_subdirectory(src/planning/dwa_planner)
add_subdirectory(src/control/control_core)
add_subdirectory(src/control/pure_pursuit_controller)

add_library(snl_all INTERFACE)
add_library(simple_navigation::all ALIAS snl_all)
set_target_properties(snl_all PROPERTIES EXPORT_NAME all)
target_link_libraries(snl_all INTERFACE
  simple_navigation::core
  simple_navigation::path
  simple_navigation::motion
  simple_navigation::costmap_2d
  simple_navigation::collision_checker
  simple_navigation::planning_core
  simple_navigation::astar_planner
  simple_navigation::dijkstra_planner
  simple_navigation::dwa_planner
  simple_navigation::control_core
  simple_navigation::pure_pursuit_controller)
snl_install(snl_all)

if(BUILD_TESTING)
  add_subdirectory(tests)
endif()

install(EXPORT simple_navigation_libraryTargets
  FILE simple_navigation_libraryTargets.cmake
  NAMESPACE simple_navigation::
  DESTINATION lib/cmake/simple_navigation_library)

include(CMakePackageConfigHelpers)
configure_package_config_file(
  cmake/simple_navigation_libraryConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/simple_navigation_libraryConfig.cmake
  INSTALL_DESTINATION lib/cmake/simple_navigation_library)
write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/simple_navigation_libraryConfigVersion.cmake
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMajorVersion)
install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/simple_navigation_libraryConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/simple_navigation_libraryConfigVersion.cmake
  DESTINATION lib/cmake/simple_navigation_library)
