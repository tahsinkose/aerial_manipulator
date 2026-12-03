#include <quad_manipulator_control/harvest.h>
#include <quad_manipulator_control/utils.h>
#include <quad_manipulator_msgs/FakeGraspingEvent.h>

#include <eigen_conversions/eigen_msg.h>
#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseArray.h>
#include <geometry_msgs/PoseStamped.h>
#include <ros/ros.h>
#include <ros/topic.h>
#include <std_srvs/Empty.h>

#include <cmath>

namespace {
// How close the robot must get to the points it flies to around the tree [m].
constexpr double kAroundTreeTolerance = 0.1;

// Pose on the orbit around the trunk at the given angle (earth frame, counterclockwise from +x), facing the trunk.
geometry_msgs::PoseStamped orbit_pose(const HarvestTarget &target, double angle) {
  geometry_msgs::PoseStamped pose;
  pose.header.frame_id = "earth";
  pose.pose.position.x = target.tree.x() + target.orbit_radius * std::cos(angle);
  pose.pose.position.y = target.tree.y() + target.orbit_radius * std::sin(angle);
  pose.pose.position.z = target.orbit_height;
  tf::quaternionEigenToMsg(Eigen::Quaterniond(Eigen::AngleAxisd(angle + M_PI, Eigen::Vector3d::UnitZ())),
                           pose.pose.orientation);
  return pose;
}

// The apples that the apple tracker has mapped, in the earth frame.
std::optional<std::vector<Eigen::Vector3d>> mapped_apples(ros::NodeHandle &nh) {
  const auto msg = ros::topic::waitForMessage<geometry_msgs::PoseArray>("apple_tracker/apples", nh, ros::Duration(5));
  if (!msg) {
    ROS_ERROR("No apples on %s", nh.resolveName("apple_tracker/apples").c_str());
    return std::nullopt;
  }
  if (msg->header.frame_id != "earth") {
    ROS_ERROR("The apples must be in the earth frame, not %s", msg->header.frame_id.c_str());
    return std::nullopt;
  }
  std::vector<Eigen::Vector3d> apples;
  for (const auto &pose : msg->poses) {
    apples.emplace_back(pose.position.x, pose.position.y, pose.position.z);
  }
  return apples;
}
}  // namespace

HarvestTarget read_harvest_target(const HarvestTarget &defaults) {
  const ros::NodeHandle private_nh("~");
  HarvestTarget target = defaults;
  target.tree = Eigen::Vector2d(private_nh.param("tree_x", defaults.tree.x()),
                                private_nh.param("tree_y", defaults.tree.y()));
  target.yaw = private_nh.param("yaw", defaults.yaw);
  if (private_nh.hasParam("basket_x") || private_nh.hasParam("basket_y")) {
    target.basket = Eigen::Vector2d(private_nh.param("basket_x", NAN), private_nh.param("basket_y", NAN));
  }
  target.orbit_radius = private_nh.param("orbit_radius", defaults.orbit_radius);
  target.orbit_height = private_nh.param("orbit_height", defaults.orbit_height);
  target.orbit_sweep = private_nh.param("orbit_sweep", defaults.orbit_sweep);
  target.orbit_speed = private_nh.param("orbit_speed", defaults.orbit_speed);
  target.max_apple_offset = private_nh.param("max_apple_offset", defaults.max_apple_offset);
  target.max_apple_height = private_nh.param("max_apple_height", defaults.max_apple_height);
  ROS_INFO("Target tree at (%.3f, %.3f), yaw %.2f; orbit radius %.2f at height %.2f over %.2f rad", target.tree.x(),
           target.tree.y(), target.yaw, target.orbit_radius, target.orbit_height, target.orbit_sweep);
  return target;
}

std::optional<Eigen::Vector3d> choose_apple(const HarvestTarget &target, const std::vector<Eigen::Vector3d> &apples) {
  // The robot faces along yaw, so it works from the opposite side of the tree.
  const Eigen::Vector2d outward(-std::cos(target.yaw), -std::sin(target.yaw));
  std::optional<Eigen::Vector3d> best;
  double best_reach = -INFINITY;
  for (const auto &apple : apples) {
    const Eigen::Vector2d offset = apple.head<2>() - target.tree;
    if (offset.norm() > target.max_apple_offset || apple.z() > target.max_apple_height) {
      continue;
    }
    const double reach = offset.dot(outward);
    if (reach > best_reach) {
      best_reach = reach;
      best = apple;
    }
  }
  return best;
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
  const ros::Publisher apple_target_pub = nh.advertise<geometry_msgs::PointStamped>("apple_tracker/target", 1, true);
  ros::ServiceClient clear_map_client = nh.serviceClient<std_srvs::Empty>("apple_tracker/clear_map");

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
  // 3- Find the apples: fly part of an orbit around the trunk, centred on the side the robot works from, while the
  // apple tracker maps the apples that the camera sees.
  ROS_INFO("Look for apples...");
  const double outward = target.yaw + M_PI;
  const double start_angle = outward - target.orbit_sweep / 2;
  if (!quad_manip.move_base(orbit_pose(target, start_angle), kAroundTreeTolerance)) {
    return "Could not reach the start of the orbit";
  }
  std_srvs::Empty clear_map;
  if (!clear_map_client.call(clear_map)) {
    return "Could not clear the map of apples";
  }
  geometry_msgs::PoseStamped centre;
  centre.header.frame_id = "earth";
  centre.pose.position.x = target.tree.x();
  centre.pose.position.y = target.tree.y();
  centre.pose.position.z = target.orbit_height;
  centre.pose.orientation.w = 1.0;
  // A negative radius orbits counterclockwise, from the start angle towards larger angles.
  if (!quad_manip.inspect_around(centre, -target.orbit_radius, target.orbit_speed, target.orbit_sweep)) {
    return "Could not orbit the tree";
  }
  const auto apples = mapped_apples(nh);
  if (!apples) {
    return "Could not get the apples that the camera found";
  }
  const auto apple = choose_apple(target, *apples);
  ROS_INFO("Found %zu apples", apples->size());
  for (const auto &a : *apples) {
    ROS_INFO("  apple at (%.3f, %.3f, %.3f)%s", a.x(), a.y(), a.z(), (apple && a == *apple) ? ", picking this one" : "");
  }
  if (!apple) {
    return "Found no apple to pick";
  }
  // 4- Move to where the approach starts, along the orbit to the middle of the side the robot works from, so that it
  // doesn't cut across the tree. The camera is used from there, starting with the chosen apple.
  geometry_msgs::PointStamped apple_in_earth;
  apple_in_earth.header.frame_id = "earth";
  apple_in_earth.header.stamp = ros::Time::now();
  tf::pointEigenToMsg(*apple, apple_in_earth.point);
  apple_target_pub.publish(apple_in_earth);
  if (!quad_manip.move_base(orbit_pose(target, outward), kAroundTreeTolerance)) {
    return "Could not move back along the orbit";
  }
  const geometry_msgs::PoseStamped standoff_pose = quad_manip.get_standoff_pose(apple_in_earth, target.yaw);
  ROS_INFO("Standoff pose: %s", ToString(standoff_pose).c_str());
  quad_manip.move_base(standoff_pose, 0.05);
  // 5- Start picking sequence.
  ROS_INFO("Pick Apple...");
  if (grasping_sub.getNumPublishers() == 0) {
    return "Nothing is publishing grasping events!";
  }
  if (!quad_manip.pick_with_camera(standoff_pose)) {
    return "Could not pick the apple";
  }
  // The arm and gripper can move as commanded without grasping anything, so check that an apple is still held. Apple
  // models are named apple or apple_<n>, so their links are <...>::apple::link or <...>::apple_<n>::link.
  ros::spinOnce();
  if (held_object.find("::apple") == std::string::npos) {
    return "Robot could not grasp the apple! Held object: " + (held_object.empty() ? std::string("none") : held_object);
  }
  ROS_INFO("Holding %s", held_object.c_str());
  // 6- Dispose apple.
  ROS_INFO("Dispose Apple...");
  if (!quad_manip.dispose(target.basket)) {
    return "Could not dispose of the apple";
  }
  // 7- Return to the start and land, since PX4 lands where the robot is once setpoints stop.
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
