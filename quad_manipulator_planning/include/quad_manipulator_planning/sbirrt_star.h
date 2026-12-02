#pragma once

#include <quad_manipulator_planning/birrt_star.h>
#include <quad_manipulator_planning/geometry.h>
#include <quad_manipulator_planning/orchard_world.h>

#include <string>
#include <vector>

namespace quad_manipulator_planning {

// What one robot of the team has to do.
struct RobotTask {
  Point start;
  Point goal;
  // Space the robot uses before the start and after the goal, such as its takeoff column or where it works at its
  // tree. The other robots keep away from it. The first polyline ends at the start, the second starts at the goal.
  Polyline before_start;
  Polyline after_goal;
};

/* sBiRRT* (Köse, "Autonomous Fruit Picking with a Team of Aerial Manipulators", METU, 2021, Algorithm 2).
 *
 * Each robot first plans its own path with BiRRT*, avoiding obstacles only. A tree is then grown in the joint
 * configuration space of the team, starting from the joint start. Robots follow their own paths (policies) until
 * robot-robot collisions are found. The colliding robots are added to the collision set of the tree node, and the
 * set is propagated to its ancestors. Robots in a node's collision set are replanned together through a random
 * sample, which locally expands the dimension of the search (sub-dimensional expansion). Nodes of the new plan are
 * added to the tree as long as they cause no robot-robot collisions, until the joint goal is reached.
 *
 * The thesis replans a collision set with BiRRT* in their joint configuration space. Here the robots of the set are
 * coupled by replanning them one at a time with BiRRT*, in a random order, each keeping clear of the robots already
 * replanned. A joint-space BiRRT* of four robots through gaps between trees needs far more samples to find a path.
 *
 * Time is not part of the state, so paths are only valid if no two of them come closer than the separation anywhere.
 * Robots can then follow their paths at any speed and in any order. */
class SBiRRTStar {
 public:
  struct Params {
    // For the robots' own paths.
    BiRRTStar::Params single;
    // For replanning robots in a collision set, which happens many times.
    BiRRTStar::Params expanded;
    // Iterations of the joint tree (l_max).
    int max_iterations = 400;
    // Smallest distance allowed between the paths of two robots.
    double separation = 1.3;
    // Attempts to shorten each path by skipping waypoints, keeping the separation.
    int shortcut_attempts = 300;
  };

  struct Result {
    bool success = false;
    std::string message;
    // From start to goal for each robot.
    std::vector<Polyline> paths;
    // Each robot's own BiRRT* path, before resolving robot-robot collisions.
    std::vector<Polyline> individual_paths;
    // Pairs of robots whose own paths collide.
    std::vector<std::pair<int, int>> initial_conflicts;
    int iterations = 0;
    int tree_size = 0;
    // The most robots that were replanned together.
    int largest_collision_set = 0;
  };

  SBiRRTStar(const Params &params, const OrchardWorld &world);

  Result plan(const std::vector<RobotTask> &tasks, unsigned seed) const;

  // The path of a robot including the space it uses before the start and after the goal.
  static Polyline occupied(const RobotTask &task, const Polyline &path);

 private:
  Params params_;
  OrchardWorld world_;
};

}  // namespace quad_manipulator_planning
