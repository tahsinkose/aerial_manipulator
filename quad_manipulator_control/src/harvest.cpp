#include <quad_manipulator_control/harvest.h>
#include <quad_manipulator_control/utils.h>
#include <quad_manipulator_msgs/FakeGraspingEvent.h>

#include <eigen_conversions/eigen_msg.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <ros/ros.h>

HarvestTarget read_harvest_target(const HarvestTarget &defaults) {
  const ros::NodeHandle private_nh("~");
  HarvestTarget target;
  target.apple_name = private_nh.param<std::string>("apple_name", defaults.apple_name);
  target.apple_position = Eigen::Vector3d(private_nh.param("apple_x", defaults.apple_position.x()),
                                          private_nh.param("apple_y", defaults.apple_position.y()),
                                          private_nh.param("apple_z", defaults.apple_position.z()));
  target.yaw = private_nh.param("yaw", defaults.yaw);
  ROS_INFO("Target apple: %s at (%.3f, %.3f, %.3f), yaw %.2f", target.apple_name.c_str(), target.apple_position.x(),
           target.apple_position.y(), target.apple_position.z(), target.yaw);
  return target;
}

std::string harvest(QuadManipulator &quad_manip, const HarvestTarget &target) {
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

  // 1 - Connect
  ROS_INFO("Connecting...");
  if (!quad_manip.wait_for_connection()) {
    return "Could not connect to PX4";
  }
  if (!quad_manip.motor_arm(true)) {
    return "Could not arm the motors";
  }
  // 2 - Takeoff
  ROS_INFO("Takeoff...");
  // Before following a path, hover until PX4's position estimate has settled after the climb, which moves it by up
  // to 0.2 m.
  constexpr double kSettleBeforePath = 10.0;
  if (!quad_manip.takeoff(QuadManipulator::kDefaultTakeoffAltitude, target.path.empty() ? 0.0 : kSettleBeforePath)) {
    return "Could not take off";
  }
  if (!target.path.empty()) {
    ROS_INFO("Follow the path...");
    if (!quad_manip.follow_path(target.path)) {
      return "Could not follow the path";
    }
  }
  // 3- Move to where the approach starts. This only needs the approximate position of the apple, the camera is used
  // from there.
  geometry_msgs::PointStamped apple_in_earth;
  apple_in_earth.header.frame_id = "earth";
  tf::pointEigenToMsg(target.apple_position, apple_in_earth.point);
  const geometry_msgs::PoseStamped standoff_pose = quad_manip.get_standoff_pose(apple_in_earth, target.yaw);
  ROS_INFO("Standoff pose: %s", ToString(standoff_pose).c_str());
  quad_manip.move_base(standoff_pose, 0.05);
  // 4- Start picking sequence.
  ROS_INFO("Pick Apple...");
  if (grasping_sub.getNumPublishers() == 0) {
    return "Nothing is publishing grasping events!";
  }
  if (!quad_manip.pick_with_camera(standoff_pose)) {
    return "Could not pick the apple";
  }
  // The arm and gripper can move as commanded without grasping anything, so check that the apple is still held.
  ros::spinOnce();
  if (held_object.find(target.apple_name) == std::string::npos) {
    return "Robot could not grasp the apple! Held object: " + (held_object.empty() ? std::string("none") : held_object);
  }
  // 5- Dispose apple.
  ROS_INFO("Dispose Apple...");
  if (!quad_manip.dispose()) {
    return "Could not dispose of the apple";
  }
  // 6- Return to the start and land, since PX4 lands where the robot is once setpoints stop.
  ROS_INFO("Return and land...");
  if (target.path.empty()) {
    return quad_manip.return_and_land() ? "" : "Could not return to the start and land";
  }
  // Back to the end of the path, which is inside the space kept for this robot at its tree, and along the path in
  // reverse.
  if (!quad_manip.follow_path({target.path.back()}) ||
      !quad_manip.follow_path({target.path.rbegin(), target.path.rend()}) || !quad_manip.land_and_disarm()) {
    return "Could not return along the path and land";
  }
  return "";
}
