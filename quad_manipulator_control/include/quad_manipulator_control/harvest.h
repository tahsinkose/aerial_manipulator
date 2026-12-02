#pragma once

#include <quad_manipulator_control/quad_manipulator.h>

#include <Eigen/Core>
#include <string>

// The apple to harvest. The robot approaches it facing along yaw, from the opposite side.
struct HarvestTarget {
  // Part of the apple's collision name in Gazebo, to check that the gripper holds this apple.
  std::string apple_name;
  // Approximate centre of the apple in the earth frame. The camera is used once the robot is close.
  Eigen::Vector3d apple_position;
  double yaw;
};

// Reads the target from the private parameters apple_name, apple_x, apple_y, apple_z and yaw, using the given
// defaults for those that are not set.
HarvestTarget read_harvest_target(const HarvestTarget &defaults);

/* Takes off, picks the apple with the camera, checks that the gripper holds it, disposes of it, returns to the start
 * and lands.
 * Returns an empty string on success, otherwise what failed. */
std::string harvest(QuadManipulator &quad_manip, const HarvestTarget &target);
