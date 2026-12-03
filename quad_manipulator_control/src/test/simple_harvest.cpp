#include <gtest/gtest.h>

#include <quad_manipulator_control/harvest.h>

#include <ros/ros.h>

namespace {
// Default target: the apple_tree of simple_harvest.world, worked from its +x side, so the robot faces along earth -x.
const HarvestTarget kDefaultTarget{Eigen::Vector2d(7.7, 0.033), 3.14};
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
