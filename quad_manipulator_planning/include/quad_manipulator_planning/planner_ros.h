#pragma once
// ROS helpers shared by the planner nodes: reading the world and planner settings, converting paths, and checking a
// team's paths independently of the planner.

#include <quad_manipulator_planning/sbirrt_star.h>

#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <string>
#include <vector>

namespace quad_manipulator_planning {

constexpr char kPlanningFrame[] = "earth";

// A list parameter of multiple_of-tuples; shuts down if it is missing or malformed.
inline std::vector<double> required_list(const ros::NodeHandle &nh, const std::string &name, size_t multiple_of) {
  std::vector<double> values;
  if (!nh.getParam(name, values) || values.empty() || values.size() % multiple_of != 0) {
    ROS_FATAL("Parameter %s/%s must be a list of %zu-tuples", nh.getNamespace().c_str(), name.c_str(), multiple_of);
    ros::shutdown();
    std::exit(1);
  }
  return values;
}

inline Polyline to_points(const std::vector<double> &values) {
  Polyline points;
  for (size_t k = 0; k + 2 < values.size(); k += 3) {
    points.emplace_back(values[k], values[k + 1], values[k + 2]);
  }
  return points;
}

inline nav_msgs::Path to_path(const Polyline &polyline) {
  nav_msgs::Path path;
  path.header.frame_id = kPlanningFrame;
  path.header.stamp = ros::Time::now();
  for (const Point &point : polyline) {
    geometry_msgs::PoseStamped pose;
    pose.header = path.header;
    pose.pose.position.x = point.x();
    pose.pose.position.y = point.y();
    pose.pose.position.z = point.z();
    pose.pose.orientation.w = 1.0;
    path.poses.push_back(pose);
  }
  return path;
}

// Points every step along the polyline, for checking the result independently of the planner's geometry code.
inline Polyline densify(const Polyline &polyline, double step) {
  Polyline points{polyline.front()};
  for (size_t k = 1; k < polyline.size(); ++k) {
    const int count = std::max(1, static_cast<int>(std::ceil((polyline[k] - polyline[k - 1]).norm() / step)));
    for (int s = 1; s <= count; ++s) {
      points.push_back(polyline[k - 1] + (polyline[k] - polyline[k - 1]) * (static_cast<double>(s) / count));
    }
  }
  return points;
}

// The orchard and planner settings, from the private parameters lower, upper, trees, tree_radius, robot_radius,
// separation and the sampling settings.
struct PlannerSetup {
  std::vector<Cylinder> obstacles;
  double robot_radius;
  OrchardWorld world;
  SBiRRTStar::Params params;
  int seed;
};

inline PlannerSetup read_planner_setup(const ros::NodeHandle &private_nh) {
  const std::vector<double> lower = required_list(private_nh, "lower", 3);
  const std::vector<double> upper = required_list(private_nh, "upper", 3);
  const std::vector<double> trees = required_list(private_nh, "trees", 2);
  const double tree_radius = private_nh.param("tree_radius", 0.5);
  const double robot_radius = private_nh.param("robot_radius", 0.5);
  std::vector<Cylinder> obstacles;
  for (size_t k = 0; k < trees.size(); k += 2) {
    obstacles.push_back({Eigen::Vector2d(trees[k], trees[k + 1]), tree_radius});
  }
  SBiRRTStar::Params params;
  params.single.max_samples = private_nh.param("single_samples", 2000);
  params.expanded.max_samples = private_nh.param("expanded_samples", 600);
  params.single.step = params.expanded.step = private_nh.param("step", 0.6);
  params.single.rewire_count = params.expanded.rewire_count = private_nh.param("rewire_count", 6);
  params.max_iterations = private_nh.param("max_iterations", 400);
  params.separation = private_nh.param("separation", 1.3);
  params.shortcut_attempts = private_nh.param("shortcut_attempts", 300);
  return {obstacles, robot_radius,
          OrchardWorld(Point(lower[0], lower[1], lower[2]), Point(upper[0], upper[1], upper[2]), obstacles,
                       robot_radius),
          params, private_nh.param("seed", 1)};
}

// Logs what sBiRRT* did, with a prefix such as the stage.
inline void log_result(const std::string &prefix, const std::vector<std::string> &robots,
                       const SBiRRTStar::Result &result, double seconds) {
  std::string conflicts;
  for (const auto &[i, j] : result.initial_conflicts) {
    conflicts += " " + robots[i] + "-" + robots[j];
  }
  ROS_INFO("%ssBiRRT*: own paths collide for%s; %d iterations, %d tree nodes, at most %d robots replanned together, "
           "%.2f s",
           prefix.c_str(), conflicts.empty() ? " none" : conflicts.c_str(), result.iterations, result.tree_size,
           result.largest_collision_set, seconds);
}

// Checks the paths independently: samples them densely, with the space used before the start and after the goal, and
// measures distances directly. Returns false, and logs why, if they come too close to each other or to a tree.
inline bool check_paths(const std::string &prefix, const PlannerSetup &setup, const std::vector<RobotTask> &tasks,
                        const std::vector<Polyline> &paths) {
  constexpr double kCheckStep = 0.02;
  double closest_robots = std::numeric_limits<double>::infinity();
  double closest_obstacle = std::numeric_limits<double>::infinity();
  std::vector<Polyline> dense;
  for (size_t i = 0; i < paths.size(); ++i) {
    dense.push_back(densify(SBiRRTStar::occupied(tasks[i], paths[i]), kCheckStep));
    for (const Point &point : densify(paths[i], kCheckStep)) {
      for (const Cylinder &obstacle : setup.obstacles) {
        closest_obstacle = std::min(closest_obstacle, (point.head<2>() - obstacle.center).norm() - obstacle.radius);
      }
    }
  }
  for (size_t i = 0; i < dense.size(); ++i) {
    for (size_t j = i + 1; j < dense.size(); ++j) {
      for (const Point &a : dense[i]) {
        for (const Point &b : dense[j]) {
          closest_robots = std::min(closest_robots, (a - b).norm());
        }
      }
    }
  }
  ROS_INFO("%sCheck: closest two robots' paths %.2f m apart (at least %.2f), closest tree %.2f m away (at least %.2f)",
           prefix.c_str(), closest_robots, setup.params.separation - kCheckStep, closest_obstacle,
           setup.robot_radius - kCheckStep);
  if (closest_robots < setup.params.separation - kCheckStep || closest_obstacle < setup.robot_radius - kCheckStep) {
    ROS_FATAL("%sThe planned paths fail the independent check", prefix.c_str());
    return false;
  }
  return true;
}

}  // namespace quad_manipulator_planning
