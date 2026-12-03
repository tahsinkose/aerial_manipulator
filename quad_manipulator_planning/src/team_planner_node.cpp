// Plans collision-free paths for a team of robots with sBiRRT* once, and publishes them latched for each robot.
#include <quad_manipulator_planning/planner_ros.h>
#include <quad_manipulator_planning/sbirrt_star.h>

#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <visualization_msgs/MarkerArray.h>

#include <chrono>
#include <string>
#include <vector>

namespace qp = quad_manipulator_planning;

int main(int argc, char **argv) {
  ros::init(argc, argv, "team_planner");
  ros::NodeHandle nh;
  ros::NodeHandle private_nh("~");

  std::vector<std::string> robots;
  if (!private_nh.getParam("robots", robots) || robots.empty()) {
    ROS_FATAL("Parameter ~robots must list the robots of the team");
    return 1;
  }
  const qp::PlannerSetup setup = qp::read_planner_setup(private_nh);
  const double ground_z = private_nh.param("ground_z", -0.24);

  std::vector<qp::RobotTask> tasks;
  for (const std::string &robot : robots) {
    const ros::NodeHandle robot_nh(private_nh, robot);
    qp::RobotTask task;
    task.start = qp::to_points(qp::required_list(robot_nh, "start", 3)).front();
    task.goal = qp::to_points(qp::required_list(robot_nh, "goal", 3)).front();
    // The robot takes off and lands straight below its start.
    task.before_start = {qp::Point(task.start.x(), task.start.y(), ground_z), task.start};
    // Where it works at its tree, starting at the goal.
    task.after_goal = {task.goal};
    qp::append(task.after_goal, qp::to_points(robot_nh.param("work_area", std::vector<double>())));
    tasks.push_back(task);
  }

  const auto begin = std::chrono::steady_clock::now();
  const qp::SBiRRTStar::Result result = qp::SBiRRTStar(setup.params, setup.world).plan(tasks, setup.seed);
  const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
  qp::log_result("", robots, result, seconds);
  if (!result.success) {
    ROS_FATAL("sBiRRT* failed: %s", result.message.c_str());
    return 1;
  }
  if (!qp::check_paths("", setup, tasks, result.paths)) {
    return 1;
  }

  std::vector<ros::Publisher> publishers;
  visualization_msgs::MarkerArray markers;
  for (size_t i = 0; i < robots.size(); ++i) {
    publishers.push_back(nh.advertise<nav_msgs::Path>(robots[i] + "/team_path", 1, true));
    publishers.back().publish(qp::to_path(result.paths[i]));
    publishers.push_back(nh.advertise<nav_msgs::Path>(robots[i] + "/individual_path", 1, true));
    publishers.back().publish(qp::to_path(result.individual_paths[i]));
    ROS_INFO("%s: %zu waypoints, %.2f m (own path %.2f m)", robots[i].c_str(), result.paths[i].size(),
             qp::polyline_length(result.paths[i]), qp::polyline_length(result.individual_paths[i]));
    visualization_msgs::Marker line;
    line.header.frame_id = qp::kPlanningFrame;
    line.ns = "team_paths";
    line.id = static_cast<int>(i);
    line.type = visualization_msgs::Marker::LINE_STRIP;
    line.scale.x = 0.05;
    line.pose.orientation.w = 1.0;
    line.color.a = 1.0;
    line.color.r = (i % 3 == 0) ? 1.0 : 0.2;
    line.color.g = (i % 3 == 1) ? 1.0 : 0.2;
    line.color.b = (i % 3 == 2 || i == 3) ? 1.0 : 0.2;
    for (const auto &pose : qp::to_path(result.paths[i]).poses) {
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
