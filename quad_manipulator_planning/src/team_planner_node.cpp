// Plans collision-free paths for a team of robots with sBiRRT* once, and publishes them latched for each robot.
#include <quad_manipulator_planning/sbirrt_star.h>

#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <visualization_msgs/MarkerArray.h>

#include <chrono>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace qp = quad_manipulator_planning;

namespace {

constexpr char kFrame[] = "earth";

std::vector<double> required(const ros::NodeHandle &nh, const std::string &name, size_t multiple_of) {
  std::vector<double> values;
  if (!nh.getParam(name, values) || values.empty() || values.size() % multiple_of != 0) {
    ROS_FATAL("Parameter %s/%s must be a list of %zu-tuples", nh.getNamespace().c_str(), name.c_str(), multiple_of);
    ros::shutdown();
    std::exit(1);
  }
  return values;
}

qp::Polyline to_points(const std::vector<double> &values) {
  qp::Polyline points;
  for (size_t k = 0; k + 2 < values.size(); k += 3) {
    points.emplace_back(values[k], values[k + 1], values[k + 2]);
  }
  return points;
}

nav_msgs::Path to_path(const qp::Polyline &polyline) {
  nav_msgs::Path path;
  path.header.frame_id = kFrame;
  path.header.stamp = ros::Time::now();
  for (const qp::Point &point : polyline) {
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
qp::Polyline densify(const qp::Polyline &polyline, double step) {
  qp::Polyline points{polyline.front()};
  for (size_t k = 1; k < polyline.size(); ++k) {
    const int count = std::max(1, static_cast<int>(std::ceil((polyline[k] - polyline[k - 1]).norm() / step)));
    for (int s = 1; s <= count; ++s) {
      points.push_back(polyline[k - 1] + (polyline[k] - polyline[k - 1]) * (static_cast<double>(s) / count));
    }
  }
  return points;
}

}  // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "team_planner");
  ros::NodeHandle nh;
  ros::NodeHandle private_nh("~");

  std::vector<std::string> robots;
  if (!private_nh.getParam("robots", robots) || robots.empty()) {
    ROS_FATAL("Parameter ~robots must list the robots of the team");
    return 1;
  }
  const std::vector<double> lower = required(private_nh, "lower", 3);
  const std::vector<double> upper = required(private_nh, "upper", 3);
  const std::vector<double> trees = required(private_nh, "trees", 2);
  const double tree_radius = private_nh.param("tree_radius", 0.5);
  const double robot_radius = private_nh.param("robot_radius", 0.5);
  const double ground_z = private_nh.param("ground_z", -0.24);

  std::vector<qp::Cylinder> obstacles;
  for (size_t k = 0; k < trees.size(); k += 2) {
    obstacles.push_back({Eigen::Vector2d(trees[k], trees[k + 1]), tree_radius});
  }
  const qp::OrchardWorld world(qp::Point(lower[0], lower[1], lower[2]), qp::Point(upper[0], upper[1], upper[2]),
                               obstacles, robot_radius);

  std::vector<qp::RobotTask> tasks;
  for (const std::string &robot : robots) {
    const ros::NodeHandle robot_nh(private_nh, robot);
    qp::RobotTask task;
    task.start = to_points(required(robot_nh, "start", 3)).front();
    task.goal = to_points(required(robot_nh, "goal", 3)).front();
    // The robot takes off and lands straight below its start.
    task.before_start = {qp::Point(task.start.x(), task.start.y(), ground_z), task.start};
    // Where it works at its tree, starting at the goal.
    task.after_goal = {task.goal};
    qp::append(task.after_goal, to_points(robot_nh.param("work_area", std::vector<double>())));
    tasks.push_back(task);
  }

  qp::SBiRRTStar::Params params;
  params.single.max_samples = private_nh.param("single_samples", 2000);
  params.expanded.max_samples = private_nh.param("expanded_samples", 600);
  params.single.step = params.expanded.step = private_nh.param("step", 0.6);
  params.single.rewire_count = params.expanded.rewire_count = private_nh.param("rewire_count", 6);
  params.max_iterations = private_nh.param("max_iterations", 400);
  params.separation = private_nh.param("separation", 1.3);
  params.shortcut_attempts = private_nh.param("shortcut_attempts", 300);
  const int seed = private_nh.param("seed", 1);

  const auto begin = std::chrono::steady_clock::now();
  const qp::SBiRRTStar::Result result = qp::SBiRRTStar(params, world).plan(tasks, static_cast<unsigned>(seed));
  const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
  std::string conflicts;
  for (const auto &[i, j] : result.initial_conflicts) {
    conflicts += " " + robots[i] + "-" + robots[j];
  }
  ROS_INFO("sBiRRT*: own paths collide for%s; %d iterations, %d tree nodes, at most %d robots replanned together, "
           "%.2f s",
           conflicts.empty() ? " none" : conflicts.c_str(), result.iterations, result.tree_size,
           result.largest_collision_set, seconds);
  if (!result.success) {
    ROS_FATAL("sBiRRT* failed: %s", result.message.c_str());
    return 1;
  }

  // Check the result independently: sample the paths densely and measure distances directly.
  constexpr double kCheckStep = 0.02;
  double closest_robots = std::numeric_limits<double>::infinity();
  double closest_obstacle = std::numeric_limits<double>::infinity();
  std::vector<qp::Polyline> dense;
  for (size_t i = 0; i < robots.size(); ++i) {
    dense.push_back(densify(qp::SBiRRTStar::occupied(tasks[i], result.paths[i]), kCheckStep));
    for (const qp::Point &point : densify(result.paths[i], kCheckStep)) {
      for (const qp::Cylinder &obstacle : obstacles) {
        closest_obstacle = std::min(closest_obstacle, (point.head<2>() - obstacle.center).norm() - obstacle.radius);
      }
    }
  }
  for (size_t i = 0; i < dense.size(); ++i) {
    for (size_t j = i + 1; j < dense.size(); ++j) {
      for (const qp::Point &a : dense[i]) {
        for (const qp::Point &b : dense[j]) {
          closest_robots = std::min(closest_robots, (a - b).norm());
        }
      }
    }
  }
  ROS_INFO("Check: closest two robots' paths %.2f m apart (at least %.2f), closest tree %.2f m away (at least %.2f)",
           closest_robots, params.separation - kCheckStep, closest_obstacle, robot_radius - kCheckStep);
  if (closest_robots < params.separation - kCheckStep || closest_obstacle < robot_radius - kCheckStep) {
    ROS_FATAL("The planned paths fail the independent check");
    return 1;
  }

  std::vector<ros::Publisher> publishers;
  visualization_msgs::MarkerArray markers;
  for (size_t i = 0; i < robots.size(); ++i) {
    publishers.push_back(nh.advertise<nav_msgs::Path>(robots[i] + "/team_path", 1, true));
    publishers.back().publish(to_path(result.paths[i]));
    publishers.push_back(nh.advertise<nav_msgs::Path>(robots[i] + "/individual_path", 1, true));
    publishers.back().publish(to_path(result.individual_paths[i]));
    ROS_INFO("%s: %zu waypoints, %.2f m (own path %.2f m)", robots[i].c_str(), result.paths[i].size(),
             qp::polyline_length(result.paths[i]), qp::polyline_length(result.individual_paths[i]));
    visualization_msgs::Marker line;
    line.header.frame_id = kFrame;
    line.ns = "team_paths";
    line.id = static_cast<int>(i);
    line.type = visualization_msgs::Marker::LINE_STRIP;
    line.scale.x = 0.05;
    line.pose.orientation.w = 1.0;
    line.color.a = 1.0;
    line.color.r = (i % 3 == 0) ? 1.0 : 0.2;
    line.color.g = (i % 3 == 1) ? 1.0 : 0.2;
    line.color.b = (i % 3 == 2 || i == 3) ? 1.0 : 0.2;
    for (const auto &pose : to_path(result.paths[i]).poses) {
      line.points.push_back(pose.pose.position);
    }
    markers.markers.push_back(line);
  }
  ros::Publisher marker_publisher = nh.advertise<visualization_msgs::MarkerArray>("team_paths", 1, true);
  marker_publisher.publish(markers);
  // Stay up so that the latched paths remain available.
  ros::spin();
  return 0;
}
