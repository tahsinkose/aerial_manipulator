#pragma once
#include <stdint.h>
#include <atomic>
#include <cmath>
#include <deque>
#include <mutex>
#include <optional>
#include <thread>

#include <Eigen/Geometry>

#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <kdl/chainiksolverpos_nr.hpp>
#include <kdl/chainiksolvervel_pinv.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/tree.hpp>
#include <kdl_parser/kdl_parser.hpp>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/CommandTOL.h>
#include <mavros_msgs/ExtendedState.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <mavros_msgs/OrbitStatus.h>
#include <ros/ros.h>
#include <sensor_msgs/JointState.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <quad_manipulator_control/visual_servo.h>

class QuadManipulator {
 public:
  static constexpr double kDefaultTakeoffAltitude = 1.5;  // in meters.
  static constexpr double kReturnAltitude = 0.8;          // in meters.

  QuadManipulator();
  ~QuadManipulator();

  /**
   * @brief Waits for connection with PX4 autopilot.
   * @param timeout Timeout in seconds.
   * @returns True if successfully connected, false otherwise
   */
  bool wait_for_connection(const ros::WallDuration &timeout = ros::WallDuration(45));

  /**
   * @brief Arms the robot.
   * @param arm Whether to arm/disarm.
   * @returns True if successfully armed, false otherwise
   */
  bool motor_arm(bool arm);

  /**
   * @brief Takes off the robot to a hardcoded altitude in local coordinate
   * frame.
   * @returns True if successfully took off, false otherwise.
   */
  bool takeoff(double altitude = kDefaultTakeoffAltitude, double settling_duration = 0.0);

  /**
   * @brief Lands the robot to ground below
   * @returns True if successfully landed, false otherwise.
   */
  bool land(const double altitude = 0.0);

  /**
   * @brief Moves the robot to passed in @p target_pose.
   * @param target_pose Target pose
   * @param position_tolerance Tolerance in Euclidean distance, defaults to 5
   * cms.
   * @param settling_duration Enforces robot to fly unconditionally until this duration expires. (in seconds)
   * @returns True if the robot ends up within the tolerance volume of @p
   * target_pose, false otherwise.
   */
  bool move_base(const geometry_msgs::PoseStamped &target_pose, double position_tolerance = 0.05,
                 double settling_duration = 0.0);

  /**
   * @brief Moves the manipulator to @p desired setpoint.
   * @param desired Goal joint positions.
   * @returns True if it was possible to move the robot to desired setpoint,
   * false otherwise.
   */
  bool move_manip(const std::vector<double> &desired);

  /**
   * @brief Moves the manipulator to @p desired setpoint.
   * @param desired Goal joint positions.
   * @returns True if it was possible to move the robot to desired setpoint,
   * false otherwise.
   */
  bool move_manip(const KDL::JntArray &desired);

  /**
   * @brief Moves the manipulator such that the end effector is located at pose.
   * @param eef_pose Goal end effector pose.
   * @returns True if it was possible to move the end effector to goal pose,
   * false otherwise.
   */
  bool move_eef(const geometry_msgs::PoseStamped& eef_pose);

  /**
   * @brief Initiates pick sequence:
   *  1. Holds @p base_pose and waits for the robot to settle there.
   *  2. Opens gripper
   *  3. Moves the manipulator such that the end effector is located at pose.
   *  4. Closes gripper.
   *  5. Moves the manipulator to 0-configuration.
   * @param base_pose Pose of UAV to make it perfectly hover at.
   * @param eef_pose Goal end effector pose.
   * @returns True if all steps succeed, false otherwise.
   */
  bool pick(const geometry_msgs::PoseStamped& base_pose, const geometry_msgs::PoseStamped &eef_pose);

  /**
   * @brief Picks an apple with visual servoing, using positions from apple_tracker.py:
   *  1. Holds @p standoff_pose and waits for the robot to settle there.
   *  2. Opens gripper and moves the manipulator to its grab configuration.
   *  3. Approaches the apple with the base and the manipulator, until the grab point stays close to it.
   *  4. Closes gripper.
   *  5. Backs away, also if the approach or closing fails.
   *  6. Moves the manipulator to 0-configuration, if the robot backed away.
   * The arm and gripper can move as commanded without holding anything, so this does not check for a grasp.
   * @param standoff_pose Pose to start from, facing the apple. See get_standoff_pose().
   * @returns True if all steps succeed, false otherwise. The robot keeps holding its position in both cases.
   */
  bool pick_with_camera(const geometry_msgs::PoseStamped &standoff_pose);

  /**
   * @brief Approaches an apple until the grab point stays close to it. The robot must be holding its position, with
   * the manipulator in its grab configuration.
   * @param forward_travel Set to how far the hold setpoint moved forward, also if this fails.
   * @param close Whether to close the gripper then. The arm follows the apple until the fingers are about to reach it.
   * @param timeout Timeout in seconds.
   * @returns True if the grab point is close enough and the gripper closed, if requested. False if the apple is lost
   * before that, on timeout or if the gripper did not close.
   */
  bool approach_apple(double &forward_travel, bool close = false, const ros::Duration &timeout = ros::Duration(120));

  /**
   * @brief Moves the manipulator to its grab configuration.
   */
  bool move_to_grab_configuration();

  /**
   * @param apple Approximate position of the apple.
   * @param yaw Yaw to face the apple with, in the same frame.
   * @param distance How far to stay back from the grab position in meters.
   * @returns Pose of the base to start pick_with_camera() from.
   */
  geometry_msgs::PoseStamped get_standoff_pose(const geometry_msgs::PointStamped &apple, double yaw,
                                               double distance = 0.45) const;

  /**
   * @brief Initiates dispose sequence:
   *  1. Moves the base to 0.8 m and then backs away and up a bit, or, if @p basket is given, moves the base so that
   *     the fruit is released above it.
   *  2. Moves the manipulator to dispose configuration.
   *  3. Opens gripper to release fruit.
   *  4. Closes gripper
   *  5. Moves the manipulator to 0-configuration.
   * @param basket Optional position of the basket in the earth frame (x, y).
   * @returns True if all steps succeed, false otherwise.
   */
  bool dispose(const std::optional<Eigen::Vector2d> &basket = std::nullopt);

  /**
   * @brief Climbs to @p altitude where it is, flies to where the robot took off from at that altitude, lands and
   * disarms. Climbing first keeps the robot clear of anything below it, such as a basket.
   * @param altitude Altitude of the flight back, in the map frame.
   * @returns True if the robot landed at the start and disarmed, false otherwise.
   */
  bool return_and_land(double altitude = kReturnAltitude);

  /**
   * @brief Flies through @p points in the earth frame, keeping the current heading. Setpoints are spaced along each
   * segment so that the robot stays close to the straight line between the points, which a path planner relies on.
   * @param points Points to fly through, in order.
   * @returns True if the robot reached the last point, false otherwise.
   */
  bool follow_path(const std::vector<Eigen::Vector3d> &points);

  /**
   * @brief Lands where the robot is and disarms.
   * @returns True if the robot landed and disarmed, false otherwise.
   */
  bool land_and_disarm();

  /**
   * @brief Opens the gripper to the limits.
   * @param timeout Timeout in seconds.
   * @returns True if it was possible to open the gripper.
   * false otherwise.
   */
  bool open_gripper(const ros::Duration &timeout = ros::Duration(15));

  /**
   * @brief Closes the gripper with desired amount.
   * @param desired Goal joint positions for grippers, defaults to {-0.4,
   * 0.4}.
   * @param timeout Timeout in seconds.
   * @returns True if it was possible to close the gripper.
   * false otherwise.
   */
  bool close_gripper(const std::vector<double> &desired = {-0.4, 0.4},
                     const ros::Duration &timeout = ros::Duration(15));

  /**
   * @brief Orbits around the setpoint @p pose with PX4's inspection orbit, facing its centre, then holds the pose where
   * the orbit ends in offboard mode.
   * @param pose Centre of the orbit, at the height to fly, in any frame convertible to vehicle's map frame.
   * @param orbit_radius Radius of the orbit, at least 1 m. It flies clockwise seen from above if positive and
   * counterclockwise if negative. The robot joins the circle at its point closest to the robot.
   * @param velocity_during_orbit Velocity during the orbit.
   * @param sweep Angle to fly around the centre, in radians.
   * @return True if the robot flew the orbit and holds its pose in offboard mode.
   */
  bool inspect_around(const geometry_msgs::PoseStamped &pose, double orbit_radius = 2.0,
                      double velocity_during_orbit = 0.5, double sweep = 3 * M_PI_2);
  /**
   * @brief Moves the robot to 'Home' location.
   * @returns True if the robot went to 'Home', false otherwise.
   */
  bool go_to_home(const ros::Duration &timeout = ros::Duration(60));

  /**
   * @brief Retrieves reco results.
   * @param intro_msg Introductory msg from user code.
   * @returns True if it was possible to fetch reco results, false otherwise
   */
  bool compute_reco_results(const std::string &intro_msg="");

  bool disable_reco();
  bool enable_reco();

  /**
   * @brief Holds robot at @p pose by streaming it as the position setpoint in the background, since PX4 leaves
   * OFFBOARD mode when setpoints stop. Continues until the next base move, a switch to another flight mode, landing
   * or unhold_still().
   * @param pose Pose to hold, defaults to the current pose of the robot.
   * @returns True if @p pose could be transformed into map frame, false otherwise. Any previous hold is kept on failure.
   */
  bool hold_still(std::optional<geometry_msgs::PoseStamped> pose = std::nullopt);

  /**
   * @brief Stops streaming the hold setpoint.
   */
  void unhold_still();

  /**
   * @brief Return the transform expressed in earth frame
   */
  std::optional<Eigen::Affine3d> express_in_earth(const geometry_msgs::PoseStamped& pose, bool should_invert);

 private:
  /**
   * @brief Waits until the robot stays close to the pose being held and moves slowly, according to its estimate.
   * @param timeout Timeout in seconds.
   * @returns True if the robot settled, false on timeout or if no pose is being held.
   */
  bool wait_until_settled(const ros::Duration &timeout = ros::Duration(30));

  /**
   * @brief Moves joints with a single trajectory. Sending it again would restart the move and slow it down.
   * @param publisher Publisher of the controller for these joints.
   * @returns True if the joints reach @p desired at most 2 s later than @p duration, false otherwise.
   */
  bool move_joints_once(const ros::Publisher &publisher, const std::vector<std::string> &joint_names,
                        const std::vector<double> &desired, double duration);

  /**
   * @brief Moves the hold setpoint backward at a steady speed and waits for the robot to follow it.
   * @param forward Horizontal forward direction of the robot in map frame.
   * @returns True if the robot moved back by about @p distance according to its estimate, false otherwise.
   */
  bool back_away(const Eigen::Vector3d &forward, double distance);

  /**
   * @returns Horizontal forward direction of the robot in map frame.
   */
  Eigen::Vector3d get_forward() const;

  /**
   * @returns True if the robot is still holding its position. If armed, it must also be in OFFBOARD mode.
   */
  bool can_servo();

  /**
   * @brief Moves the position of the hold setpoint.
   * @returns False if no pose is being held.
   */
  bool set_hold_position(const Eigen::Vector3d &position);

  std::optional<Eigen::Vector3d> get_hold_position();

  /**
   * @brief Takes the newest apple position that can be converted. Newer ones stay until the pose of the robot arrives.
   */
  std::optional<AppleObservation> take_observation();

  /**
   * @brief Converts an apple position from the camera.
   * @returns std::nullopt if the pose of the robot is not available yet for the time of the image.
   */
  std::optional<AppleObservation> to_observation(const geometry_msgs::PointStamped &apple);

  Eigen::VectorXd get_arm_joints() const;

  /**
   * @brief Updates @p servo and sends its command to the arm, but not to the base.
   */
  ServoCommand servo_step(VisualServo &servo, const ros::Time &previous);

  /**
   * @brief Closes the gripper. The arm follows the apple until the fingers are about to reach it.
   */
  bool close_on_apple(VisualServo &servo);

  /**
   * @brief Streams the hold setpoint, if there is one, until the object is destroyed.
   */
  void stream_hold_setpoint();

  /**
   * @returns True if a hold setpoint is being streamed, false otherwise.
   */
  bool is_holding();

  /**
   * @brief Receives state information of the robot, e.g. armed, mode.
   * @param msg mavros_msgs::State message representing the robot state.
   */
  void state_cb(const mavros_msgs::State::ConstPtr &msg);

  /**
   * @brief Receives extended state information of the robot, e.g. landed, vtol.
   * @param msg mavros_msgs::ExtendedState message representing the extended robot state.
   */
  void extended_state_cb(const mavros_msgs::ExtendedState::ConstPtr &msg);

  /**
   * @brief Receives the pose of the robot in local coordinate frame.
   * @param msg geometry_msgs::PoseStamped message representing the pose of the
   * robot in local coordinate frame.
   */
  void local_pose_cb(const geometry_msgs::PoseStamped::ConstPtr &msg);

  /**
   * @brief Receives the velocity of the robot in local coordinate frame.
   * @param msg geometry_msgs::TwistStamped message representing the velocity of the
   * robot in local coordinate frame.
   */
  void local_vel_cb(const geometry_msgs::TwistStamped::ConstPtr &msg);

  /**
   * @brief Receives the execution state of orbit action.
   * @param msg mavros_msgs::OrbitStatus message representing the current execution state of the vehicle on orbit.
   */
  void orbit_state_cb(const mavros_msgs::OrbitStatus::ConstPtr &msg);

  /**
   * @brief Receives the joint states of the robot.
   */
  void joint_states_cb(const sensor_msgs::JointState::ConstPtr &msg);

  /**
   * @brief Sends request and waits for specified mode, if the robot is already
   * not in that mode.
   * @param mode String representation of mode.
   * @param timeout Timeout in seconds.
   * @returns True if the robot transitions into the specified @p mode in @p
   * timeout seconds, false otherwise.
   */
  bool wait_for_mode(const std::string &mode, uint8_t base_mode = mavros_msgs::SetModeRequest::MAV_MODE_PREFLIGHT,
                     const ros::Duration &timeout = ros::Duration(15));

  /**
   * @brief Waits for armed status, if not already armed.
   * @param arm Whether to arm/disarm.
   * @param timeout Timeout in seconds.
   * @returns True if the robot transitions into the armed status in @p timeout
   * seconds, false otherwise.
   */
  bool wait_for_armed(bool arm, const ros::Duration &timeout = ros::Duration(15));

  /**
   * @brief Check whether the specified @p joint_names of manipulator is in @p desired pose.
   * @param joint_names Name of the joints to check for in position.
   * @param desired Desired joint configurations.
   * @returns True if the respective joints of manipulator is in @p desired pose, false otherwise.
   */
  bool in_pose(const std::vector<std::string> &joint_names, const std::vector<double> &desired);

  /**
   * @brief Moves the gripper to @p desired joint configuration.
   * @param desired Desired joint configurations.
   * @param timeout Timeout in seconds.
   * @returns True if it was possible to move the gripper to desired setpoint,
   * false otherwise.
   */
  bool cmd_gripper(const std::vector<double> &desired, const ros::Duration &timeout = ros::Duration(15));

  /**
   * @brief Moves the manipulator to @p desired joint configuration.
   * @param desired Desired joint configurations.
   * @param timeout Timeout in seconds.
   * @returns True if it was possible to move the manipulator to desired setpoint,
   * false otherwise.
   */
  bool cmd_manip(const std::vector<double> &desired, const ros::Duration &timeout = ros::Duration(15));

  /**
   * @brief Transforms the @p target_pose into map frame.
   * @param target_pose Target pose in any expressible frame wrt. map frame.
   * @returns geometry_msgs::PoseStamped in map frame if it was possible to transform, std::nullopt otherwise.
   */
  std::optional<geometry_msgs::PoseStamped> target_in_map(const geometry_msgs::PoseStamped &target_pose);

  /**
   * @brief Returns landed status of the robot
   */
  bool is_landed(uint8_t goal_status = mavros_msgs::ExtendedState::LANDED_STATE_ON_GROUND);

  /**
   * @brief Computes IK for @p eef_pose.
   * @param eef_pose Goal end effector pose.
   * @param cartesian_tolerance 6D (position + orientation) cartesian tolerance.
   * @returns The computed IK solution as a KDL::JntArray for the end effector pose if successful and within @p
   * cartesian_tolerance, false otherwise.
   */
  std::optional<KDL::JntArray> compute_ik(const geometry_msgs::PoseStamped &eef_pose,
                                          const double &cartesian_tolerance = 0.02);

 private:
  mavros_msgs::State current_state_;
  mavros_msgs::ExtendedState extended_current_state_;
  geometry_msgs::PoseStamped local_pose_;
  geometry_msgs::TwistStamped local_velocity_;
  std::map<std::string, double> joint_states_;
  std::optional<mavros_msgs::OrbitStatus::_state_type> orbit_state_;

  ros::NodeHandle nh_;
  ros::Subscriber mav_state_sub_;
  ros::Subscriber extended_state_sub_;
  ros::Subscriber mav_local_pose_sub_;
  ros::Subscriber mav_local_vel_sub_;
  ros::Subscriber joint_states_sub_;
  ros::Subscriber orbit_execution_state_sub_;
  ros::Subscriber apple_sub_;


  ros::ServiceClient arming_client_;
  ros::ServiceClient set_mode_client_;
  ros::ServiceClient landing_client_;
  ros::ServiceClient command_client_;
  ros::ServiceClient reco_cmd_client_;
  ros::ServiceClient reco_results_client_;

  ros::Publisher local_pos_pub_;
  ros::Publisher arm_control_pub_;
  ros::Publisher hand_control_pub_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  std::shared_ptr<KDL::Tree> kdl_tree_;
  std::shared_ptr<KDL::Chain> eef_chain_;
  std::shared_ptr<KDL::ChainFkSolverPos_recursive> fk_solver_;
  std::shared_ptr<KDL::ChainIkSolverVel_pinv> vel_solver_;
  std::shared_ptr<KDL::ChainIkSolverPos_NR> ik_solver_;

  ServoParams servo_params_;
  std::unique_ptr<ArmServo> arm_servo_;                // From base_link to the grab point.
  std::deque<geometry_msgs::PointStamped> apples_;  // Positions from the tracker, newest last.

  std::mutex hold_mutex_;  // Guards hold_setpoint_ and publishing it.
  std::optional<geometry_msgs::PoseStamped> hold_setpoint_;
  std::atomic<bool> stop_hold_thread_{false};
  std::thread hold_thread_;
};