/* Maps the apples of the trees on a robot's tour: takes off, and for each tree flies the leg planned for the team to
 * it, orbits the tree fully and on to the side facing the next one while the apple tracker maps the apples that the
 * camera sees, then returns to where it took off and lands. It picks nothing.
 *
 * The tour comes from the tour planner (quad_manipulator_planning/tour_planner), which plans the legs of all robots of
 * a stage together and publishes them as <robot>/tour_path_<k>. The robot reports each orbit it finishes on
 * tour_progress and waits for team_stage to allow the next leg, since the legs of a stage are only clear of the other
 * robots once they have all finished their orbits of the stage before.
 *
 * Private parameters: planner, the tour planner's node name, from whose parameters the robot reads its start, tour and
 * orbit (default /tour_planner); robot, its name in them (default: the namespace of this node, such as uav1); and
 * orbit_speed (default 0.3 m/s). */
#include <quad_manipulator_control/quad_manipulator.h>
#include <quad_manipulator_planning/tour.h>

#include <eigen_conversions/eigen_msg.h>
#include <geometry_msgs/PoseStamped.h>
#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <ros/topic.h>
#include <std_msgs/UInt32.h>

#include <cmath>
#include <optional>
#include <string>
#include <vector>

namespace qp = quad_manipulator_planning;

namespace {

// How close the robot must get to the start of an orbit [m].
constexpr double kOrbitStartTolerance = 0.1;

std::vector<double> required_list(const ros::NodeHandle &nh, const std::string &name) {
  std::vector<double> values;
  if (!nh.getParam(name, values) || values.empty()) {
    ROS_FATAL("Missing the parameter %s/%s", nh.getNamespace().c_str(), name.c_str());
    ros::shutdown();
    std::exit(1);
  }
  return values;
}

// Pose on the orbit around the tree at the given angle (earth frame, counterclockwise from +x), facing the tree.
geometry_msgs::PoseStamped orbit_pose(const Eigen::Vector2d &tree, double angle, const qp::TourParams &params) {
  geometry_msgs::PoseStamped pose;
  pose.header.frame_id = "earth";
  pose.pose.position.x = tree.x() + params.orbit_radius * std::cos(angle);
  pose.pose.position.y = tree.y() + params.orbit_radius * std::sin(angle);
  pose.pose.position.z = params.orbit_height;
  tf::quaternionEigenToMsg(Eigen::Quaterniond(Eigen::AngleAxisd(angle + M_PI, Eigen::Vector3d::UnitZ())),
                           pose.pose.orientation);
  return pose;
}

std::optional<std::vector<Eigen::Vector3d>> leg(ros::NodeHandle &nh, size_t stage) {
  const std::string topic = "tour_path_" + std::to_string(stage);
  const auto path = ros::topic::waitForMessage<nav_msgs::Path>(topic, nh, ros::Duration(120));
  if (!path || path->poses.empty() || path->header.frame_id != "earth") {
    ROS_ERROR("No path in the earth frame on %s", nh.resolveName(topic).c_str());
    return std::nullopt;
  }
  std::vector<Eigen::Vector3d> points;
  for (const auto &pose : path->poses) {
    points.emplace_back(pose.pose.position.x, pose.pose.position.y, pose.pose.position.z);
  }
  return points;
}

}  // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "apple_mapper");
  ros::NodeHandle nh;
  const ros::NodeHandle private_nh("~");
  std::string robot = ros::this_node::getNamespace();
  robot.erase(0, robot.find_first_not_of('/'));
  robot = private_nh.param("robot", robot);
  const ros::NodeHandle planner_nh(private_nh.param<std::string>("planner", "/tour_planner"));
  const ros::NodeHandle robot_nh(planner_nh, robot);
  const double orbit_speed = private_nh.param("orbit_speed", 0.3);

  // The same tour as the planner's.
  qp::TourParams params;
  params.orbit_radius = planner_nh.param("orbit_radius", params.orbit_radius);
  params.orbit_height = planner_nh.param("orbit_height", params.orbit_height);
  const std::vector<double> start = required_list(robot_nh, "start");
  const std::vector<double> values = required_list(robot_nh, "tour");
  std::vector<Eigen::Vector2d> trees;
  for (size_t k = 0; k + 1 < values.size(); k += 2) {
    trees.emplace_back(values[k], values[k + 1]);
  }
  const std::vector<qp::TreeVisit> visits = qp::tour_visits(qp::Point(start[0], start[1], start[2]), trees);

  unsigned team_stage = 0;
  const ros::Subscriber stage_sub = nh.subscribe<std_msgs::UInt32>(
      "/team_stage", 1, [&team_stage](const std_msgs::UInt32::ConstPtr &msg) { team_stage = msg->data; });
  const ros::Publisher progress_pub = nh.advertise<std_msgs::UInt32>("tour_progress", 1, true);
  const auto wait_for_stage = [&](unsigned stage) {
    if (team_stage < stage) {
      ROS_INFO("Waiting for the team to finish stage %u", stage - 1);
    }
    while (ros::ok() && team_stage < stage) {
      ros::spinOnce();
      ros::Duration(0.1).sleep();
    }
    return ros::ok();
  };

  QuadManipulator quad_manip;
  const auto fail = [](const std::string &what) {
    ROS_ERROR("Mapping failed: %s", what.c_str());
    return 1;
  };
  if (!quad_manip.wait_for_connection()) {
    return fail("Could not connect to PX4");
  }
  if (!quad_manip.motor_arm(true)) {
    return fail("Could not arm the motors");
  }
  // Hover until PX4's position estimate has settled after the climb before following a path.
  constexpr double kSettleBeforePath = 10.0;
  if (!quad_manip.takeoff(QuadManipulator::kDefaultTakeoffAltitude, kSettleBeforePath)) {
    return fail("Could not take off");
  }
  for (size_t k = 0; k <= visits.size(); ++k) {
    const auto path = leg(nh, k);
    if (!path) {
      return fail("No leg for stage " + std::to_string(k));
    }
    if (!wait_for_stage(k)) {
      return fail("Interrupted");
    }
    // The leg starts where the robot leaves the last tree, next to the end of its orbit.
    ROS_INFO("Stage %zu: leg of %zu points to (%.2f, %.2f, %.2f)", k, path->size(), path->back().x(),
             path->back().y(), path->back().z());
    if (!quad_manip.follow_path(*path)) {
      return fail("Could not follow the leg of stage " + std::to_string(k));
    }
    if (k == visits.size()) {
      break;
    }
    const qp::TreeVisit &visit = visits[k];
    ROS_INFO("Stage %zu: orbit the tree at (%.2f, %.2f) over %.2f rad", k, visit.tree.x(), visit.tree.y(), visit.sweep);
    if (!quad_manip.move_base(orbit_pose(visit.tree, visit.entry_angle, params), kOrbitStartTolerance)) {
      return fail("Could not reach the orbit around the tree at stage " + std::to_string(k));
    }
    geometry_msgs::PoseStamped centre;
    centre.header.frame_id = "earth";
    centre.pose.position.x = visit.tree.x();
    centre.pose.position.y = visit.tree.y();
    centre.pose.position.z = params.orbit_height;
    centre.pose.orientation.w = 1.0;
    // A negative radius orbits counterclockwise.
    if (!quad_manip.inspect_around(centre, -params.orbit_radius, orbit_speed, visit.sweep)) {
      return fail("Could not orbit the tree at stage " + std::to_string(k));
    }
    std_msgs::UInt32 progress;
    progress.data = static_cast<unsigned>(k + 1);
    progress_pub.publish(progress);
  }
  if (!quad_manip.land_and_disarm()) {
    return fail("Could not land");
  }
  ROS_INFO("Mapping finished");
  return 0;
}
