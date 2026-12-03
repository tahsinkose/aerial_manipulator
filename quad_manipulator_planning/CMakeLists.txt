cmake_minimum_required(VERSION 2.8.3)
project(quad_manipulator_planning)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  nav_msgs
  geometry_msgs
  visualization_msgs
  std_msgs
  cmake_modules
)
find_package(Eigen3 REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
)

set(CMAKE_CXX_STANDARD 17)
# Planning is slow without optimisation, and the workspace doesn't set a build type.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(
  -Wall
  -Werror
  -pedantic
)

# The planners don't depend on ROS.
add_library(${PROJECT_NAME} src/geometry.cpp src/orchard_world.cpp src/birrt_star.cpp src/sbirrt_star.cpp src/tour.cpp)

add_executable(team_planner src/team_planner_node.cpp)
target_link_libraries(team_planner ${PROJECT_NAME} ${catkin_LIBRARIES})
add_executable(tour_planner src/tour_planner_node.cpp)
target_link_libraries(tour_planner ${PROJECT_NAME} ${catkin_LIBRARIES})

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_planning test/test_planning.cpp)
  target_link_libraries(test_planning ${PROJECT_NAME})
  catkin_add_gtest(test_tour test/test_tour.cpp)
  target_link_libraries(test_tour ${PROJECT_NAME})
endif()

install(
  DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
)
install(TARGETS ${PROJECT_NAME} team_planner tour_planner
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
