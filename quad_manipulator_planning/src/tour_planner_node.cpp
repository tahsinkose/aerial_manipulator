/* Plans the tours of a team of robots that each visit a list of trees, such as to orbit them and map their apples, and
 * paces the team through them.
 *
 * A tour is flown in stages: in stage k every robot flies a leg to its k-th tree and orbits it, and the last stage
 * returns every robot to its start. All legs of a stage are planned together with sBiRRT*, so that they keep clear of
 * each other and of the other robots' orbits in that stage. Since time is not part of the plan, a robot starts the leg
 * of stage k only once every robot has finished its orbit of stage k - 1. Robots report the number of orbits they have
 * finished on <robot>/tour_progress, and the node publishes the stage the team may fly on team_stage.
 *
 * Publishes, latched, for each robot and stage k: <robot>/tour_path_<k> (the leg) and <robot>/tour_individual_path_<k>
 * (the robot's own path before resolving conflicts), and tour_paths (markers of all legs).
 *
 * Private parameters: robots, the orchard and planner settings read by read_planner_setup(), the tour settings
 * orbit_radius, orbit_height, portal_distance, portal_height and ground_z, and for each robot start (x, y, z) and tour
 * (x, y of each tree in order). */
#include <quad_manipulator_planning/planner_ros.h>
#include <quad_manipulator_planning/sbirrt_star.h>
#include <quad_manipulator_planning/tour.h>

#include <nav_msgs/Path.h>
#include <ros/ros.h>
#include <std_msgs/UInt32.h>
#include <visualization_msgs/MarkerArray.h>

#include <algorithm>
#include <chrono>
#include <string>
#include <vector>

namespace qp = quad_manipulator_planning;

int main(int argc, char **argv) {
  ros::init(argc, argv, "tour_planner");
  ros::NodeHandle nh;
  ros::NodeHandle private_nh("~");

  std::vector<std::string> robots;
  if (!private_nh.getParam("robots", robots) || robots.empty()) {
    ROS_FATAL("Parameter ~robots must list the robots of the team");
    return 1;
  }
  const qp::PlannerSetup setup = qp::read_planner_setup(private_nh);
  qp::TourParams tour;
  tour.orbit_radius = private_nh.param("orbit_radius", tour.orbit_radius);
  tour.orbit_height = private_nh.param("orbit_height", tour.orbit_height);
  tour.portal_distance = private_nh.param("portal_distance", tour.portal_distance);
  tour.portal_height = private_nh.param("portal_height", tour.portal_height);
  tour.ground_z = private_nh.param("ground_z", tour.ground_z);

  // tasks[i][k]: robot i, stage k.
  std::vector<std::vector<qp::RobotTask>> tasks;
  size_t stages = 0;
  for (const std::string &robot : robots) {
    const ros::NodeHandle robot_nh(private_nh, robot);
    const qp::Point start = qp::to_points(qp::required_list(robot_nh, "start", 3)).front();
    const std::vector<double> values = qp::required_list(robot_nh, "tour", 2);
    std::vector<Eigen::Vector2d> trees;
    for (size_t k = 0; k < values.size(); k += 2) {
      trees.emplace_back(values[k], values[k + 1]);
    }
    tasks.push_back(qp::tour_tasks(start, trees, tour));
    if (stages != 0 && tasks.back().size() != stages) {
      ROS_FATAL("All robots must visit the same number of trees");
      return 1;
    }
    stages = tasks.back().size();
  }

  std::vector<ros::Publisher> publishers;
  visualization_msgs::MarkerArray markers;
  for (size_t k = 0; k < stages; ++k) {
    const std::string prefix =
        k + 1 < stages ? "Stage " + std::to_string(k) + " (to tree " + std::to_string(k + 1) + "): "
                       : "Stage " + std::to_string(k) + " (return): ";
    std::vector<qp::RobotTask> stage_tasks;
    for (const auto &robot_tasks : tasks) {
      stage_tasks.push_back(robot_tasks[k]);
    }
    const auto begin = std::chrono::steady_clock::now();
    const qp::SBiRRTStar::Result result =
        qp::SBiRRTStar(setup.params, setup.world).plan(stage_tasks, static_cast<unsigned>(setup.seed + k));
    const double seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
    qp::log_result(prefix, robots, result, seconds);
    if (!result.success) {
      ROS_FATAL("%ssBiRRT* failed: %s", prefix.c_str(), result.message.c_str());
      return 1;
    }
    if (!qp::check_paths(prefix, setup, stage_tasks, result.paths)) {
      return 1;
    }
    for (size_t i = 0; i < robots.size(); ++i) {
      const std::string suffix = "_" + std::to_string(k);
      publishers.push_back(nh.advertise<nav_msgs::Path>(robots[i] + "/tour_path" + suffix, 1, true));
      publishers.back().publish(qp::to_path(result.paths[i]));
      publishers.push_back(nh.advertise<nav_msgs::Path>(robots[i] + "/tour_individual_path" + suffix, 1, true));
      publishers.back().publish(qp::to_path(result.individual_paths[i]));
      ROS_INFO("%s%s: %.2f m (own path %.2f m)", prefix.c_str(), robots[i].c_str(),
               qp::polyline_length(result.paths[i]), qp::polyline_length(result.individual_paths[i]));
      visualization_msgs::Marker line;
      line.header.frame_id = qp::kPlanningFrame;
      line.ns = "stage_" + std::to_string(k);
      line.id = static_cast<int>(i);
      line.type = visualization_msgs::Marker::LINE_STRIP;
      line.scale.x = 0.05;
      line.pose.orientation.w = 1.0;
      line.color.a = 1.0;
      line.color.r = (i % 3 == 0) ? 1.0 : 0.2;
      line.color.g = (i % 3 == 1) ? 1.0 : 0.2;
      line.color.b = (i % 3 == 2 || i == 3) ? 1.0 : 0.2;
      for (const auto &pose : qp::to_path(qp::SBiRRTStar::occupied(stage_tasks[i], result.paths[i])).poses) {
        line.points.push_back(pose.pose.position);
      }
      markers.markers.push_back(line);
    }
  }
  ros::Publisher marker_publisher = nh.advertise<visualization_msgs::MarkerArray>("tour_paths", 1, true);
  marker_publisher.publish(markers);

  // Pace the team: the stage it may fly is the fewest orbits any robot has finished.
  std::vector<unsigned> progress(robots.size(), 0);
  ros::Publisher stage_publisher = nh.advertise<std_msgs::UInt32>("team_stage", 1, true);
  std_msgs::UInt32 stage;
  stage.data = 0;
  stage_publisher.publish(stage);
  std::vector<ros::Subscriber> subscribers;
  for (size_t i = 0; i < robots.size(); ++i) {
    subscribers.push_back(nh.subscribe<std_msgs::UInt32>(
        robots[i] + "/tour_progress", 10, [&, i](const std_msgs::UInt32::ConstPtr &msg) {
          progress[i] = std::max(progress[i], msg->data);
          const unsigned team = *std::min_element(progress.begin(), progress.end());
          if (team > stage.data) {
            stage.data = team;
            ROS_INFO("All robots have finished %u orbits: stage %u may start", team, team);
            stage_publisher.publish(stage);
          }
        }));
  }
  ros::spin();
  return 0;
}
