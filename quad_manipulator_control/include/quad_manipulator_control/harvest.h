#pragma once

#include <quad_manipulator_control/quad_manipulator.h>

#include <Eigen/Core>
#include <optional>
#include <string>
#include <vector>

// The tree to harvest an apple from. The robot finds the apples on the side of the tree it works from by flying part
// of an orbit around the trunk, and picks the one that sticks out furthest to that side.
struct HarvestTarget {
  // Position of the trunk in the earth frame.
  Eigen::Vector2d tree;
  // Heading of the robot when it picks, so it works from the side of the tree opposite to this heading.
  double yaw;
  // Optional path in the earth frame, from above where the robot takes off to where it starts working at its tree,
  // such as one planned for a team so that robots keep clear of each other. The robot flies it after taking off and
  // back in reverse before landing. Without it, the robot flies straight to its tree and back to where it took off.
  std::vector<Eigen::Vector3d> path = {};
  // Optional position of the basket in the earth frame. Without it, the robot drops the apple behind where it picked.
  std::optional<Eigen::Vector2d> basket = std::nullopt;
  // The orbit that finds the apples: its radius around the trunk, at least 1 m for PX4, its height above the earth
  // frame, the angle it sweeps, centred on the side the robot works from, and the speed along it.
  double orbit_radius = 1.0;
  double orbit_height = 0.8;
  double orbit_sweep = 2.0;
  double orbit_speed = 0.25;
  // Apples further from the trunk, horizontally, or higher, belong to another tree or are out of reach.
  double max_apple_offset = 0.5;
  double max_apple_height = 1.2;
};

// Reads the target from the private parameters tree_x, tree_y and yaw, and optionally basket_x and basket_y (both or
// neither), orbit_radius, orbit_height, orbit_sweep, orbit_speed, max_apple_offset and max_apple_height, using the given
// defaults for those that are not set.
HarvestTarget read_harvest_target(const HarvestTarget &defaults);

// Returns the apple to pick, out of apples in the earth frame: of those near enough to the trunk and low enough, the
// one that sticks out furthest to the side the robot works from. Returns nothing if there is none.
std::optional<Eigen::Vector3d> choose_apple(const HarvestTarget &target, const std::vector<Eigen::Vector3d> &apples);

/* Takes off, flies the path if there is one, orbits part of the tree to find its apples with the camera, picks one,
 * checks that the gripper holds an apple, disposes of it, returns to the start and lands.
 * Returns an empty string on success, otherwise what failed. */
std::string harvest(QuadManipulator &quad_manip, const HarvestTarget &target);
