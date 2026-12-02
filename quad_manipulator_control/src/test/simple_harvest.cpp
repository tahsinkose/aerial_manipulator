#include <gtest/gtest.h>

#include <quad_manipulator_control/harvest.h>

#include <ros/ros.h>

namespace {
// Default target. The apple's centre is about 3 cm above the origin of its link, and its collision name in Gazebo
// contains apple::link, unlike the collisions of the tree itself. The robot faces the apple along earth -x.
const HarvestTarget kDefaultTarget{"apple::link", Eigen::Vector3d(7.737, -0.075, 0.274), 3.14};
}  // namespace

TEST(QuadManipulatorTest, SimpleHarvest) {
  const HarvestTarget target = read_harvest_target(kDefaultTarget);
  QuadManipulator quad_manip;
  const std::string error = harvest(quad_manip, target);
  EXPECT_TRUE(error.empty()) << error;
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  ros::init(argc, argv, "simple_harvest");
  ros::NodeHandle nh;
  return RUN_ALL_TESTS();
}
