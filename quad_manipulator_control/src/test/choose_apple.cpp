#include <gtest/gtest.h>

#include <quad_manipulator_control/harvest.h>

#include <cmath>

namespace {
// A tree at (11, -2), worked from its +x side, so the robot faces along -x.
HarvestTarget target() { return HarvestTarget{Eigen::Vector2d(11.0, -2.0), M_PI}; }
}  // namespace

TEST(ChooseApple, PicksTheAppleFurthestToTheRobotsSide) {
  const std::vector<Eigen::Vector3d> apples = {
      {11.00, -2.10, 0.30}, {11.04, -2.00, 0.27}, {10.98, -1.90, 0.33}, {10.90, -2.00, 0.30}};
  const auto apple = choose_apple(target(), apples);
  ASSERT_TRUE(apple);
  EXPECT_EQ(*apple, apples[1]);
}

TEST(ChooseApple, FollowsTheSideTheRobotWorksFrom) {
  HarvestTarget from_west = target();
  from_west.yaw = 0.0;
  const std::vector<Eigen::Vector3d> apples = {{11.04, -2.00, 0.27}, {10.90, -2.00, 0.30}};
  const auto apple = choose_apple(from_west, apples);
  ASSERT_TRUE(apple);
  EXPECT_EQ(*apple, apples[1]);
}

TEST(ChooseApple, IgnoresApplesOfOtherTreesAndOutOfReach) {
  const std::vector<Eigen::Vector3d> apples = {
      // Hangs on the next tree, 4 m away.
      {11.10, 2.00, 0.30},
      // Further out than any apple of this tree, but too high.
      {11.30, -2.00, 1.50},
      {11.02, -2.00, 0.30}};
  const auto apple = choose_apple(target(), apples);
  ASSERT_TRUE(apple);
  EXPECT_EQ(*apple, apples[2]);
}

TEST(ChooseApple, ReturnsNothingWithoutApples) {
  EXPECT_FALSE(choose_apple(target(), {}));
  EXPECT_FALSE(choose_apple(target(), {{13.0, -2.0, 0.3}}));
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
