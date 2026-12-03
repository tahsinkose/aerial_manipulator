cmake_minimum_required(VERSION 2.8.3)
project(quad_manipulator_control)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  geometry_msgs
  nav_msgs
  tf
  message_generation
  std_msgs
  mavros_msgs
  cmake_modules
  trajectory_msgs
  eigen_conversions
  quad_manipulator_msgs
  quad_manipulator_planning
  kdl_parser
  std_srvs
)

catkin_package()

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

set(CMAKE_CXX_STANDARD 17)

add_compile_options(
  -Wall
  -Werror
  -pedantic
)
add_library(quad_manipulator src/quad_manipulator.cpp src/utils.cpp src/visual_servo.cpp src/harvest.cpp)
target_link_libraries(quad_manipulator ${catkin_LIBRARIES})

add_executable(batch_test_reco_orchard src/batch_test_reco_orchard.cpp)
target_link_libraries(batch_test_reco_orchard quad_manipulator)

add_executable(simple_fly_test src/simple_fly_test.cpp)
target_link_libraries(simple_fly_test quad_manipulator)

add_executable(harvest src/harvest_node.cpp)
target_link_libraries(harvest quad_manipulator)

add_executable(apple_mapper src/apple_mapper_node.cpp)
target_link_libraries(apple_mapper quad_manipulator)



if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  catkin_add_gtest(test_visual_servo src/test/visual_servo.cpp)
  target_link_libraries(test_visual_servo quad_manipulator ${catkin_LIBRARIES})
  catkin_add_gtest(test_choose_apple src/test/choose_apple.cpp)
  target_link_libraries(test_choose_apple quad_manipulator ${catkin_LIBRARIES})
  add_rostest_gtest(test_simple_pick_fly_dispose test/simple_pick_fly_dispose.test
    src/test/simple_pick_fly_dispose.cpp)
  target_link_libraries(test_simple_pick_fly_dispose quad_manipulator ${catkin_LIBRARIES})

  add_rostest_gtest(test_simple_orchard_patrol test/simple_orchard_patrol.test
    src/test/simple_orchard_patrol.cpp)
  target_link_libraries(test_simple_orchard_patrol quad_manipulator ${catkin_LIBRARIES})

  add_rostest_gtest(test_simple_harvest test/simple_harvest.test
    src/test/simple_harvest.cpp)
  target_link_libraries(test_simple_harvest quad_manipulator ${catkin_LIBRARIES})
  add_rostest(test/orchard_harvest.test DEPENDENCIES test_simple_harvest)
endif()

install(
  DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
  FILES_MATCHING PATTERN "*.h"
)

install(DIRECTORY config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

install(DIRECTORY launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})