#include <gtest/gtest.h>

#include <quad_manipulator_control/quad_manipulator.h>
#include <quad_manipulator_control/utils.h>
#include <quad_manipulator_msgs/FakeGraspingEvent.h>

#include <eigen_conversions/eigen_msg.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <ros/ros.h>

#include <string>

namespace {
// Default centre of the apple, which is about 3 cm above the origin of its link.
const Eigen::Vector3d kApplePosition(7.737, -0.075, 0.274);
// Default part of the apple's collision name in Gazebo. Collisions of the tree itself do not contain this.
constexpr const char *kAppleName = "apple::link";
// The robot faces the apple along earth -x.
constexpr double kYaw = 3.14;
}

TEST(QuadManipulatorTest, SimpleHarvest) {
  // Track what the gripper holds according to Gazebo. Callbacks are processed while QuadManipulator spins.
  using quad_manipulator_msgs::FakeGraspingEvent;
  std::string held_object;
  ros::NodeHandle nh;
  const boost::function<void(const FakeGraspingEvent::ConstPtr &)> grasping_cb =
      [&held_object](const FakeGraspingEvent::ConstPtr &msg) {
        if (msg->event_type == FakeGraspingEvent::GRASPING) {
          held_object = msg->object;
        } else if (msg->event_type == FakeGraspingEvent::DETACH && msg->object == held_object) {
          held_object.clear();
        }
      };
  const ros::Subscriber grasping_sub = nh.subscribe<FakeGraspingEvent>("fake_grasping_status", 10, grasping_cb);

  const ros::NodeHandle private_nh("~");
  const std::string apple_name = private_nh.param<std::string>("apple_name", kAppleName);
  const Eigen::Vector3d apple_position(private_nh.param("apple_x", kApplePosition.x()),
                                       private_nh.param("apple_y", kApplePosition.y()),
                                       private_nh.param("apple_z", kApplePosition.z()));
  ROS_INFO("Target apple: %s at (%.3f, %.3f, %.3f)", apple_name.c_str(), apple_position.x(), apple_position.y(),
           apple_position.z());

  QuadManipulator quad_manip;
  // 1 - Connect
  ROS_INFO("Connecting...");
  ASSERT_TRUE(quad_manip.wait_for_connection());
  ASSERT_TRUE(quad_manip.motor_arm(true));
  // 2 - Takeoff
  ROS_INFO("Takeoff...");
  ASSERT_TRUE(quad_manip.takeoff());
  // 3- Move to where the approach starts. This only needs the approximate position of the apple, the camera is used
  // from there.
  geometry_msgs::PointStamped apple_in_earth;
  apple_in_earth.header.frame_id = "earth";
  tf::pointEigenToMsg(apple_position, apple_in_earth.point);
  const geometry_msgs::PoseStamped standoff_pose = quad_manip.get_standoff_pose(apple_in_earth, kYaw);
  ROS_INFO("Standoff pose: %s", ToString(standoff_pose).c_str());
  quad_manip.move_base(standoff_pose, 0.05);
  // 4- Start picking sequence.
  ROS_INFO("Pick Apple...");
  ASSERT_GT(grasping_sub.getNumPublishers(), 0u) << "Nothing is publishing grasping events!";
  ASSERT_TRUE(quad_manip.pick_with_camera(standoff_pose));
  // The arm and gripper can move as commanded without grasping anything, so check that the apple is still held.
  ros::spinOnce();
  ASSERT_NE(held_object.find(apple_name), std::string::npos)
      << "Robot could not grasp the apple! Held object: " << (held_object.empty() ? "none" : held_object);
  // 5- Dispose apple.
  ROS_INFO("Dispose Apple...");
  ASSERT_TRUE(quad_manip.dispose());
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  ros::init(argc, argv, "simple_harvest");
  ros::NodeHandle nh;
  return RUN_ALL_TESTS();
}