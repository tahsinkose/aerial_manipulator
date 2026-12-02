#pragma once

#include <quad_manipulator_control/quad_manipulator.h>

#include <Eigen/Core>
#include <string>
#include <vector>

// The apple to harvest. The robot approaches it facing along yaw, from the opposite side.
struct HarvestTarget {
  // Part of the apple's collision name in Gazebo, to check that the gripper holds this apple.
  std::string apple_name;
  // Approximate centre of the apple in the earth frame. The camera is used once the robot is close.
  Eigen::Vector3d apple_position;
  double yaw;
  // Optional path in the earth frame, from above where the robot takes off to where the approach to the apple starts,
  // such as one planned for a team so that robots keep clear of each other. The robot flies it after taking off and
  // back in reverse before landing. Without it, the robot flies straight to the apple and back to where it took off.
  std::vector<Eigen::Vector3d> path = {};
};

// Reads the target from the private parameters apple_name, apple_x, apple_y, apple_z and yaw, using the given
// defaults for those that are not set.
HarvestTarget read_harvest_target(const HarvestTarget &defaults);

/* Takes off, flies the path if there is one, picks the apple with the camera, checks that the gripper holds it,
 * disposes of it, returns to the start and lands.
 * Returns an empty string on success, otherwise what failed. */
std::string harvest(QuadManipulator &quad_manip, const HarvestTarget &target);
