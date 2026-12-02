#include <quad_manipulator_control/harvest.h>

#include <ros/ros.h>

#include <cmath>

// Harvests one apple, given by the private parameters apple_name, apple_x, apple_y, apple_z and yaw.
int main(int argc, char **argv) {
  ros::init(argc, argv, "harvest");
  ros::NodeHandle nh;
  const ros::NodeHandle private_nh("~");
  for (const char *name : {"apple_name", "apple_x", "apple_y", "apple_z", "yaw"}) {
    if (!private_nh.hasParam(name)) {
      ROS_FATAL("Missing the private parameter %s", name);
      return 1;
    }
  }
  const HarvestTarget target = read_harvest_target({"", Eigen::Vector3d::Constant(NAN), NAN});

  QuadManipulator quad_manip;
  const std::string error = harvest(quad_manip, target);
  if (!error.empty()) {
    ROS_ERROR("Harvest failed: %s", error.c_str());
    return 1;
  }
  ROS_INFO("Harvest finished");
  return 0;
}
