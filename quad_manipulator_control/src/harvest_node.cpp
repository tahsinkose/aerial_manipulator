#include <quad_manipulator_control/harvest.h>

#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <ros/topic.h>

#include <cmath>

/* Harvests one apple from the tree given by the private parameters tree_x, tree_y and yaw, as described for
 * read_harvest_target(). If the private parameter use_team_path is true, the robot flies the path published on
 * team_path, such as by team_planner. */
int main(int argc, char **argv) {
  ros::init(argc, argv, "harvest");
  ros::NodeHandle nh;
  const ros::NodeHandle private_nh("~");
  for (const char *name : {"tree_x", "tree_y", "yaw"}) {
    if (!private_nh.hasParam(name)) {
      ROS_FATAL("Missing the private parameter %s", name);
      return 1;
    }
  }
  if (private_nh.hasParam("basket_x") != private_nh.hasParam("basket_y")) {
    ROS_FATAL("Give both basket_x and basket_y, or neither");
    return 1;
  }
  HarvestTarget target = read_harvest_target({Eigen::Vector2d::Constant(NAN), NAN});
  if (private_nh.param("use_team_path", false)) {
    const auto path = ros::topic::waitForMessage<nav_msgs::Path>("team_path", nh, ros::Duration(60));
    if (!path || path->poses.empty()) {
      ROS_FATAL("No path on %s", nh.resolveName("team_path").c_str());
      return 1;
    }
    if (path->header.frame_id != "earth") {
      ROS_FATAL("The path must be in the earth frame, not %s", path->header.frame_id.c_str());
      return 1;
    }
    for (const auto &pose : path->poses) {
      target.path.emplace_back(pose.pose.position.x, pose.pose.position.y, pose.pose.position.z);
    }
    ROS_INFO("Path with %zu points from (%.2f, %.2f, %.2f) to (%.2f, %.2f, %.2f)", target.path.size(),
             target.path.front().x(), target.path.front().y(), target.path.front().z(), target.path.back().x(),
             target.path.back().y(), target.path.back().z());
  }

  QuadManipulator quad_manip;
  const std::string error = harvest(quad_manip, target);
  if (!error.empty()) {
    ROS_ERROR("Harvest failed: %s", error.c_str());
    return 1;
  }
  ROS_INFO("Harvest finished");
  return 0;
}
