#pragma once

#include <quad_manipulator_planning/sbirrt_star.h>

#include <Eigen/Core>
#include <vector>

namespace quad_manipulator_planning {

// How a robot visits the trees of its tour: it arrives at a portal next to the tree, moves in to the orbit, flies a
// full orbit around the trunk and on to the side facing where it goes next, and leaves from the portal there.
struct TourParams {
  // The orbit around each trunk, counterclockwise seen from above. PX4's orbit needs a radius of at least 1 m.
  double orbit_radius = 1.0;
  double orbit_height = 0.8;
  // Where legs start and end: this far from the trunk, outside the space the planner keeps around trees.
  double portal_distance = 1.6;
  double portal_height = 1.0;
  // Angle between the points of an orbit given to the planner [rad].
  double orbit_step = 0.2;
  // Height of the ground, where the robot takes off and lands.
  double ground_z = -0.24;
};

// Counterclockwise angle from one direction to another, in [0, 2 pi).
double ccw_angle(double from, double to);

// The angle a robot sweeps around a tree when it enters the orbit at entry_angle and leaves at exit_angle: a full
// orbit, then on to the exit.
double tour_sweep(double entry_angle, double exit_angle);

// The point at portal_distance from the trunk in the direction of toward, at portal_height.
Point portal(const Eigen::Vector2d &tree, const Eigen::Vector2d &toward, const TourParams &params);

// Points of the orbit around tree from entry_angle, counterclockwise over sweep, at orbit_height.
Polyline orbit_points(const Eigen::Vector2d &tree, double entry_angle, double sweep, const TourParams &params);

// How a robot orbits a tree of its tour: from the side facing where it comes from, counterclockwise over a full orbit
// and on to the side facing where it goes next.
struct TreeVisit {
  Eigen::Vector2d tree;
  double entry_angle;
  double sweep;
};

// The visits of a robot that starts at start, visits the trees in order and returns to start.
std::vector<TreeVisit> tour_visits(const Point &start, const std::vector<Eigen::Vector2d> &trees);

/* The planning tasks of a robot that takes off below start, visits the trees in order and returns to start to land:
 * one task per tree, then one for the return. Task k goes from where the robot leaves the previous tree (or start) to
 * the portal of tree k. Its after_goal is the robot's orbit around tree k up to the portal it leaves from, so that other
 * robots keep clear of it while it orbits. Its before_start is the move out from the previous orbit (or the takeoff). */
std::vector<RobotTask> tour_tasks(const Point &start, const std::vector<Eigen::Vector2d> &trees,
                                  const TourParams &params);

}  // namespace quad_manipulator_planning
