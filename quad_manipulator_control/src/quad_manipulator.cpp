#include <quad_manipulator_control/quad_manipulator.h>
#include <quad_manipulator_control/utils.h>

#include <quad_manipulator_msgs/RecoCmd.h>
#include <quad_manipulator_msgs/RecoStats.h>

#include <eigen_conversions/eigen_msg.h>
#include <mavros_msgs/CommandLong.h>
#include <tf/transform_listener.h>
#include <trajectory_msgs/JointTrajectory.h>
#include <vector>
#include <cmath>

namespace {
constexpr const char *kOffboardMode = "OFFBOARD";
constexpr const char *kAutoLoiterMode = "AUTO.LOITER";
constexpr const char *kStabilizedMode = "STABILIZED";
constexpr const char *kReturnHomeMode = "AUTO.RTL";
constexpr double kArmRetryPeriod = 0.5;        // in seconds.
constexpr double kJointTolerance = 1e-2;       // in rad.
constexpr double kLinearVelTolerance = 1e-2;   // in meters
constexpr double kAngularVelTolerance = 3e-2;  // in rad
const std::vector<std::string> kValidFlightModes{"MANUAL",        "ACRO",         "ALTCTL",        "POSCTL",
                                                 kOffboardMode,   "STABILIZED",   "RATTITUDE",     "AUTO.MISSION",
                                                 kAutoLoiterMode, "AUTO.TAKEOFF", kReturnHomeMode, "AUTO.LAND",
                                                 "AUTO.RTGS",     "AUTO.READY",   "GUIDED"};

const std::vector<std::string> kArmJointNames{"arm_joint_1", "arm_joint_2", "arm_joint_3"};
const std::vector<std::string> kGraspJointNames{"grasp_joint_1", "grasp_joint_2"};
constexpr const int kMavInspectionOrbitCmd = 36;   // MAV_CMD::MAV_CMD_DO_INSPECTION_ORBIT
constexpr const char *kMapFrame = "map";
constexpr const char *kRobotDescriptionParamName = "robot_description";
constexpr const char *kEarthFrame = "earth";
constexpr const char *kBaseLinkFrame = "base_link";
constexpr const char *kBaseFootprintFrame = "base_footprint";
constexpr const char *kArmBaseLinkFrame = "arm_base_link";
constexpr const char *kArmTipLinkFrame = "arm_eef";

const std::vector<double> kArmDisposeFromAir = {0.0, -0.37, -0.99};
const std::vector<double> kArmDisposeFromGround = {0.69, 0.19, 0.0};
const std::vector<double> kArmZero = {0.0, 0.0, 0.0};
const std::vector<double> kGripperFullClose = {0.0, 0.0};
// Joint limits of the arm, see quad_manipulator_sim.xacro.
const std::vector<double> kArmLowerLimits = {-3.14, -3.14, -5.19};
const std::vector<double> kArmUpperLimits = {3.14, 3.14, 0.0};
// The robot has settled when it meets both tolerances for this long.
constexpr double kSettledPositionTolerance = 0.05;  // in meters
constexpr double kSettledVelocityTolerance = 0.1;   // in m/s
constexpr double kSettledDuration = 1.0;            // in seconds
// Visual servoing.
const std::vector<double> kArmGrab = {0.0, 2.10, -1.85};  // Keeps the apple in view of the camera.
const std::vector<double> kGripperGrab = {-0.4, 0.4};
// Held apples are this far in front of arm_eef, along its x axis. The tip cannot reach the centre of the apple, since
// arm_link_3 would touch the apple first.
constexpr double kGrabPointOffset = 0.032;       // in meters
constexpr double kServoRate = 20.0;              // in Hz
constexpr size_t kMaxWaitingApples = 10;
constexpr double kArmStreamDuration = 0.1;       // in seconds
constexpr double kArmMoveDuration = 4.0;         // in seconds
constexpr double kGripperCloseDuration = 1.0;    // in seconds
// The arm stops following the apple when both fingers are closed to this. In parked tests the apple was attached at
// 0.50 to 0.55, after at least 0.1 s of contact.
constexpr double kFollowUntilFinger = 0.62;      // in rad
constexpr double kBackAwaySpeed = 0.05;          // in m/s
constexpr double kBackAwayTolerance = 0.1;       // in meters
constexpr double kBackAwayTimeout = 10.0;        // in seconds, after the setpoint stops
constexpr double kMinBackAwayDistance = 0.02;    // in meters
}  // namespace

QuadManipulator::QuadManipulator() {
  mav_state_sub_ = nh_.subscribe<mavros_msgs::State>("mavros/state", 10, &QuadManipulator::state_cb, this);
  extended_state_sub_ =
      nh_.subscribe<mavros_msgs::ExtendedState>("mavros/extended_state", 10, &QuadManipulator::extended_state_cb, this);
  mav_local_pose_sub_ = nh_.subscribe<geometry_msgs::PoseStamped>("mavros/local_position/pose", 100,
                                                                  &QuadManipulator::local_pose_cb, this);
  mav_local_vel_sub_ = nh_.subscribe<geometry_msgs::TwistStamped>("mavros/local_position/velocity_local", 100,
                                                                  &QuadManipulator::local_vel_cb, this);
  orbit_execution_state_sub_ = nh_.subscribe<mavros_msgs::OrbitStatus>("mavros/orbit_status/execution", 1,
                                                                       &QuadManipulator::orbit_state_cb, this);
  // These are all we need for now.
  for (const auto &jn : kArmJointNames) {
    joint_states_[jn] = 0.0;
  }
  for (const auto &jn : kGraspJointNames) {
    joint_states_[jn] = 0.0;
  }

  joint_states_sub_ =
      nh_.subscribe<sensor_msgs::JointState>("joint_states", 100, &QuadManipulator::joint_states_cb, this);
  local_pos_pub_ = nh_.advertise<geometry_msgs::PoseStamped>("mavros/setpoint_position/local", 10);

  arming_client_ = nh_.serviceClient<mavros_msgs::CommandBool>("mavros/cmd/arming");
  landing_client_ = nh_.serviceClient<mavros_msgs::CommandTOL>("mavros/cmd/land");
  set_mode_client_ = nh_.serviceClient<mavros_msgs::SetMode>("mavros/set_mode");
  command_client_ = nh_.serviceClient<mavros_msgs::CommandLong>("mavros/cmd/command");
  // TODO Make these robot-specific.
  reco_cmd_client_ = nh_.serviceClient<quad_manipulator_msgs::RecoCmd>("/reco_cmd");
  reco_results_client_ = nh_.serviceClient<quad_manipulator_msgs::RecoStats>("/reco_results");
  arm_control_pub_ = nh_.advertise<trajectory_msgs::JointTrajectory>("arm_controller/command", 10);
  hand_control_pub_ = nh_.advertise<trajectory_msgs::JointTrajectory>("grasp_controller/command", 10);
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>();
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

  kdl_tree_ = std::make_shared<KDL::Tree>();
  if (!kdl_parser::treeFromParam(kRobotDescriptionParamName, *kdl_tree_)) {
    const std::string err_msg = "KDL parser failed to parse robot description for " + nh_.getNamespace();
    ROS_ERROR("%s", err_msg.c_str());
    throw std::runtime_error(err_msg);
  }
  eef_chain_ = std::make_shared<KDL::Chain>();
  if (!kdl_tree_->getChain(kArmBaseLinkFrame, kArmTipLinkFrame, *eef_chain_)) {
    const std::string err_msg = "KDL parser failed to get chain between " + std::string(kArmBaseLinkFrame) + " and " +
                                std::string(kArmTipLinkFrame) + ".";
    ROS_ERROR("%s", err_msg.c_str());
    throw std::runtime_error(err_msg);
  }
  fk_solver_ = std::make_shared<KDL::ChainFkSolverPos_recursive>(*eef_chain_);
  vel_solver_ = std::make_shared<KDL::ChainIkSolverVel_pinv>(*eef_chain_);
  ik_solver_ = std::make_shared<KDL::ChainIkSolverPos_NR>(*eef_chain_, *fk_solver_, *vel_solver_, 1000, 1e-6);
  KDL::Chain grab_chain;
  if (!kdl_tree_->getChain(kBaseLinkFrame, kArmTipLinkFrame, grab_chain) ||
      grab_chain.getNrOfJoints() != kArmJointNames.size()) {
    const std::string err_msg = "KDL parser failed to get chain between " + std::string(kBaseLinkFrame) + " and " +
                                std::string(kArmTipLinkFrame) + ".";
    ROS_ERROR("%s", err_msg.c_str());
    throw std::runtime_error(err_msg);
  }
  grab_chain.addSegment(KDL::Segment("grab_point", KDL::Joint(KDL::Joint::None),
                                     KDL::Frame(KDL::Vector(kGrabPointOffset, 0.0, 0.0))));
  const auto to_eigen = [](const std::vector<double> &v) {
    return Eigen::VectorXd(Eigen::Map<const Eigen::VectorXd>(v.data(), v.size()));
  };
  arm_servo_ = std::make_unique<ArmServo>(grab_chain, to_eigen(kArmGrab), to_eigen(kArmLowerLimits),
                                          to_eigen(kArmUpperLimits));
  servo_params_.grab_point = arm_servo_->grab_point(to_eigen(kArmGrab));
  apple_sub_ = nh_.subscribe<geometry_msgs::PointStamped>(
      "apple_tracker/position", 5, [this](const geometry_msgs::PointStamped::ConstPtr &msg) {
        apples_.push_back(*msg);
        if (apples_.size() > kMaxWaitingApples) {
          apples_.pop_front();
        }
      });
  // Start this last: the constructor can throw above, and a running thread must be joined.
  hold_thread_ = std::thread(&QuadManipulator::stream_hold_setpoint, this);
}

QuadManipulator::~QuadManipulator() {
  stop_hold_thread_ = true;
  if (hold_thread_.joinable()) {
    hold_thread_.join();
  }
}

void QuadManipulator::state_cb(const mavros_msgs::State::ConstPtr &msg) {
  current_state_ = *msg;
  ROS_DEBUG("Received current state with mode %s", msg->mode.c_str());
}

void QuadManipulator::extended_state_cb(const mavros_msgs::ExtendedState::ConstPtr &msg) {
  extended_current_state_ = *msg;
}

void QuadManipulator::local_pose_cb(const geometry_msgs::PoseStamped::ConstPtr &msg) {
  local_pose_ = *msg;
  ROS_DEBUG("Received current pose: %s", ToString(local_pose_).c_str());
}

void QuadManipulator::local_vel_cb(const geometry_msgs::TwistStamped::ConstPtr &msg) {
  local_velocity_ = *msg;
  ROS_DEBUG("Received current velocity: %s", ToString(local_velocity_).c_str());
}

void QuadManipulator::joint_states_cb(const sensor_msgs::JointState::ConstPtr &msg) {
  for (size_t i = 0; i < msg->name.size(); i++) {
    const std::string &jn = msg->name[i];
    if (joint_states_.count(jn) != 0) {
      joint_states_[jn] = msg->position[i];
    }
  }
  ROS_DEBUG("Updated joint states: %s", ToString(joint_states_).c_str());
}

void QuadManipulator::orbit_state_cb(const mavros_msgs::OrbitStatus::ConstPtr &msg) {
  orbit_state_ = msg->state;
}

bool QuadManipulator::wait_for_connection(const ros::WallDuration &timeout) {
  // the setpoint publishing rate MUST be faster than 2Hz
  ros::Rate rate(20.0);
  // wait for FCU connection
  ros::WallTime init = ros::WallTime::now();
  ros::WallTime connection_end_timeout = init + timeout;
  while (ros::ok() && current_state_.connected != true && ros::WallTime::now() < connection_end_timeout) {
    ros::spinOnce();
    rate.sleep();
  }
  if (!current_state_.connected) {
    ROS_ERROR("Couldn't connect to the board!");
    return false;
  } else {
    ROS_INFO("Connected to the board!");
  }
  return true;
}

bool QuadManipulator::motor_arm(bool arm) {
  ros::Rate rate(20.0);
  geometry_msgs::PoseStamped dummy;

  // send a few setpoints before starting
  for (int i = 100; ros::ok() && i > 0; --i) {
    local_pos_pub_.publish(dummy);
    ros::spinOnce();
    rate.sleep();
  }

  if (!wait_for_mode(kOffboardMode)) {
    return false;
  }
  if (!wait_for_armed(arm)) {
    return false;
  }
  return true;
}

bool QuadManipulator::takeoff(double altitude, double settling_duration) {
  const bool armed = wait_for_armed(true);
  if (!armed) {
    ROS_ERROR("Could not takeoff when disarmed");
    return false;
  }
  geometry_msgs::PoseStamped map_T_takeoff;
  map_T_takeoff.pose.position.x = local_pose_.pose.position.x;
  map_T_takeoff.pose.position.y = local_pose_.pose.position.y;
  map_T_takeoff.pose.position.z = altitude;
  map_T_takeoff.pose.orientation = local_pose_.pose.orientation;
  // In takeoff robot is not perfectly stable, hence enforce a looser constraint.
  return move_base(map_T_takeoff, 0.0625, settling_duration);
}

bool QuadManipulator::land(const double altitude) {
  mavros_msgs::CommandTOL srv_land;
  srv_land.request.altitude = altitude;
  uint8_t goal_status = fabs(altitude) < 1e-3 ? mavros_msgs::ExtendedState::LANDED_STATE_ON_GROUND
                                              : mavros_msgs::ExtendedState::LANDED_STATE_IN_AIR;
  bool success = landing_client_.call(srv_land) && srv_land.response.success;
  if (success) {
    unhold_still();
    ros::Rate rate(10.0);
    while (ros::ok() && !is_landed(goal_status)) {
      rate.sleep();
      ros::spinOnce();
    }
    return true;
  } else {
    return false;
  }
}

bool QuadManipulator::is_landed(uint8_t goal_status) {
  return extended_current_state_.landed_state == goal_status;
}

bool QuadManipulator::move_base(const geometry_msgs::PoseStamped &target_pose, double position_tolerance,
                                double settling_duration) {
  // the setpoint publishing rate MUST be faster than 2Hz
  ros::Rate rate(20.0);
  double dist = DBL_MAX;
  const auto map_T_target = target_in_map(target_pose);
  if (!map_T_target) {
    return false;
  }
  ROS_INFO("Going to pose: %s", ToString(*map_T_target).c_str());
  // Make sure we are in offboard mode.
  if (!wait_for_mode(kOffboardMode)) {
    return false;
  }
  ros::Time start_time = ros::Time::now();
  ros::Time settle_end_time = start_time + ros::Duration(settling_duration);
  // This move takes over from any pose being held.
  unhold_still();
  do {
    local_pos_pub_.publish(*map_T_target);

    ros::spinOnce();
    rate.sleep();
    dist = sqrt(pow((local_pose_.pose.position.x - map_T_target->pose.position.x), 2) +
                pow((local_pose_.pose.position.y - map_T_target->pose.position.y), 2) +
                pow((local_pose_.pose.position.z - map_T_target->pose.position.z), 2));
    ROS_DEBUG("Distance to target: %lf", dist);
  } while (ros::ok() && (dist > position_tolerance || ros::Time::now() < settle_end_time));

  if (!ros::ok()) {
    return false;
  }
  return true;
}

bool QuadManipulator::wait_for_mode(const std::string &mode, uint8_t base_mode, const ros::Duration &timeout) {
  if (current_state_.mode == mode) {
    if (mode != kOffboardMode) {
      unhold_still();
    }
    ROS_INFO("Robot is already in %s mode", mode.c_str());
    return true;
  }
  if (std::find(kValidFlightModes.begin(), kValidFlightModes.end(), mode) == kValidFlightModes.end()) {
    ROS_ERROR("Unknown flight mode %s. Failing!", mode.c_str());
    return false;
  }
  mavros_msgs::SetMode set_mode;
  set_mode.request.base_mode = base_mode;
  set_mode.request.custom_mode = mode;
  if (set_mode_client_.call(set_mode) && set_mode.response.mode_sent) {
    ROS_INFO("Sent %s mode request.", mode.c_str());
  } else {
    ROS_ERROR("Could not sent %s mode request!", mode.c_str());
    return false;
  }

  ros::Rate rate(20.0);
  ros::Time start_time = ros::Time::now();
  ros::Time mode_wait_timeout = start_time + timeout;
  while (ros::ok() && current_state_.mode != mode && ros::Time::now() < mode_wait_timeout) {
    ROS_DEBUG("Current mode: %s. Pending until %s mode..", current_state_.mode.c_str(), mode.c_str());
    set_mode_client_.call(set_mode);
    ros::spinOnce();
    rate.sleep();
    // Do not mix the dummy setpoint with a pose being held.
    if (!is_holding()) {
      geometry_msgs::PoseStamped dummy;
      local_pos_pub_.publish(dummy);
    }
  }
  const bool result = current_state_.mode == mode;
  if (result && mode != kOffboardMode) {
    unhold_still();
  }
  ROS_INFO("Finishing %s in %s mode ", (result ? "successfully" : "unsuccessfully"), current_state_.mode.c_str());
  return result;
}

bool QuadManipulator::wait_for_armed(bool arm, const ros::Duration &timeout) {
  mavros_msgs::CommandBool arming_cmd;
  arming_cmd.request.value = arm;
  if (current_state_.armed == arm) {
    ROS_INFO("Robot is already %s!", (arm ? "armed" : "disarmed"));
    return true;
  }

  bool accepted = arming_client_.call(arming_cmd) && arming_cmd.response.success;
  if (accepted) {
    ROS_INFO("Vehicle motor_%s request is sent!", (arm ? "armed" : "disarmed"));
  } else if (arm) {
    // PX4 checks a single accelerometer sample when arming, so one noisy sample can reject the request.
    ROS_WARN("Vehicle motor_armed request was rejected. Retrying..");
  } else {
    ROS_ERROR("Vehicle motor_disarmed request could not be sent. Failing..");
    return false;
  }
  ros::Rate rate(20.0);
  ros::Time start_time = ros::Time::now();
  ros::Time end_timeout = start_time + timeout;
  ros::Time next_request_time = start_time + ros::Duration(kArmRetryPeriod);
  ROS_INFO("Waiting for %s status..", (arm ? "armed" : "disarmed"));
  while (ros::ok() && current_state_.armed != arm && ros::Time::now() < end_timeout) {
    if (!accepted && ros::Time::now() >= next_request_time) {
      accepted = arming_client_.call(arming_cmd) && arming_cmd.response.success;
      ROS_INFO("Vehicle motor_armed retry was %s", (accepted ? "accepted" : "rejected"));
      next_request_time = ros::Time::now() + ros::Duration(kArmRetryPeriod);
    }
    // Keep sending setpoints while arming, so that PX4 does not leave OFFBOARD mode.
    if (arm && !is_holding()) {
      geometry_msgs::PoseStamped dummy;
      local_pos_pub_.publish(dummy);
    }
    ros::spinOnce();
    rate.sleep();
  }
  const bool result = current_state_.armed == arm;
  ROS_INFO("%s %s", (arm ? "Armed" : "Disarmed"), (result ? "successfully" : "unsuccessfully"));
  return result;
}

bool QuadManipulator::in_pose(const std::vector<std::string> &joint_names, const std::vector<double> &desired) {
  for (size_t i = 0; i < joint_names.size(); i++) {
    const auto &jn = joint_names[i];
    if (!joint_states_.count(jn)) {
      ROS_ERROR("Unknown joint %s", jn.c_str());
      return false;
    }
    if (fabs(joint_states_[jn] - desired[i]) > kJointTolerance) {
      return false;
    }
  }
  return true;
}

bool QuadManipulator::cmd_gripper(const std::vector<double> &desired, const ros::Duration &timeout) {
  trajectory_msgs::JointTrajectory grasp_trajectory;
  grasp_trajectory.joint_names = kGraspJointNames;
  trajectory_msgs::JointTrajectoryPoint trajectory_point;
  trajectory_point.positions = desired;
  trajectory_point.time_from_start = ros::Duration(1.0);  // Make it by default 1.0 seconds
  grasp_trajectory.points.push_back(trajectory_point);

  ros::Rate rate(20.0);
  ros::Time start_time = ros::Time::now();
  ros::Time orbit_end_timeout = start_time + timeout;
  while (ros::ok() && !in_pose(kGraspJointNames, trajectory_point.positions) && ros::Time::now() < orbit_end_timeout) {
    grasp_trajectory.header.stamp = ros::Time::now();
    hand_control_pub_.publish(grasp_trajectory);
    ros::spinOnce();
    rate.sleep();
  }
  if (in_pose(kGraspJointNames, trajectory_point.positions)) {
    ros::Duration(0.2).sleep();
    return true;
  }
  return false;
}

bool QuadManipulator::cmd_manip(const std::vector<double> &desired, const ros::Duration &timeout) {
  trajectory_msgs::JointTrajectory arm_trajectory;
  arm_trajectory.joint_names = kArmJointNames;
  trajectory_msgs::JointTrajectoryPoint trajectory_point;
  trajectory_point.positions = desired;
  trajectory_point.time_from_start = ros::Duration(2.5);  // Make it by default 2.5 seconds for now
  arm_trajectory.points.push_back(trajectory_point);

  ros::Rate rate(20.0);
  ros::Time start_time = ros::Time::now();
  ros::Time orbit_end_timeout = start_time + timeout;
  while (ros::ok() && !in_pose(kArmJointNames, trajectory_point.positions) && ros::Time::now() < orbit_end_timeout) {
    arm_trajectory.header.stamp = ros::Time::now();
    arm_control_pub_.publish(arm_trajectory);
    ros::spinOnce();
    rate.sleep();
  }
  return in_pose(kArmJointNames, trajectory_point.positions);
}

bool QuadManipulator::open_gripper(const ros::Duration &timeout) {
  ROS_INFO("Opening gripper..");
  const bool is_open = cmd_gripper({-0.8, 0.8}, timeout);
  ROS_INFO("Grippers %s", (is_open ? "are open" : "could not be fully opened"));
  return is_open;
}

bool QuadManipulator::close_gripper(const std::vector<double> &desired, const ros::Duration &timeout) {
  ROS_INFO("Closing gripper..");
  const bool is_closed = cmd_gripper(desired, timeout);
  ROS_INFO("Grippers %s", (is_closed ? "are closed" : "could not be closed"));
  return is_closed;
}

bool QuadManipulator::move_manip(const std::vector<double> &desired) {
  // ROS_INFO("Moving arm to desired setpoint: %s", ToString(desired).c_str());
  const bool moved = cmd_manip(desired);
  ROS_INFO("Arm %s", (moved ? "successfully moved" : "could not be moved"));
  return moved;
}

bool QuadManipulator::move_manip(const KDL::JntArray &desired) {
  std::vector<double> desired_v(desired.data.size());
  Eigen::VectorXd::Map(&desired_v[0], desired.data.size()) = desired.data;
  return move_manip(desired_v);
}

bool QuadManipulator::inspect_around(const geometry_msgs::PoseStamped &pose, double orbit_radius,
                                     double velocity_during_orbit, double sweep) {
  if (is_landed()) {
    ROS_WARN("Robot seems to be landed on ground. Need to takeoff first..");
    bool took_off = takeoff();
    if (!took_off) {
      ROS_ERROR("Failed to takeoff before orbit. Failing!");
      return false;
    }
    ROS_INFO("Prerequisite takeoff successful for orbitting.");
  }
  mavros_msgs::CommandLong orbit_srv;
  orbit_srv.request.broadcast = false;
  orbit_srv.request.command = kMavInspectionOrbitCmd;
  orbit_srv.request.confirmation = 1;
  orbit_srv.request.param1 = orbit_radius;
  orbit_srv.request.param2 = velocity_during_orbit;

  const auto map_T_target = target_in_map(pose);
  if (!map_T_target) {
    return false;
  }
  orbit_srv.request.param4 = sweep;
  ROS_INFO("Center: %s for orbit", ToString(*map_T_target).c_str());
  const auto map_T_target_in_ned = px4_ned_T_map(*map_T_target);
  ROS_INFO("Center: %s for orbit", ToString(map_T_target_in_ned).c_str());
  orbit_srv.request.param5 = map_T_target_in_ned.pose.position.x;
  orbit_srv.request.param6 = map_T_target_in_ned.pose.position.y;
  orbit_srv.request.param7 = map_T_target_in_ned.pose.position.z;

  // Forget the state of an earlier orbit.
  ros::spinOnce();
  orbit_state_ = std::nullopt;
  bool sent = command_client_.call(orbit_srv);
  if (!(sent && orbit_srv.response.success)) {
    ROS_ERROR("PX4 did not accept the orbit!");
    return false;
  }

  bool timed_out = false;
  ros::Rate rate(20.0);
  ros::Time orbit_start_timeout = ros::Time::now() + ros::Duration(30);
  while (ros::ok() && orbit_state_ != mavros_msgs::OrbitStatus::ORBIT_EXECUTION_STATE_STARTED) {
    if (ros::Time::now() >= orbit_start_timeout) {
      timed_out = true;
      break;
    }
    ros::spinOnce();
    rate.sleep();
  }
  if (timed_out) {
    ROS_ERROR("Orbit didn't start in time. This is a failure");
    return false;
  } else {
    ROS_INFO("Base started to move for orbit!");
  }
  ros::Time orbit_end_timeout = ros::Time::now() + ros::Duration(100);
  // Poll until base is stabilized or timeout
  while (ros::ok() && orbit_state_ != mavros_msgs::OrbitStatus::ORBIT_EXECUTION_STATE_FINISHED) {
    if (ros::Time::now() >= orbit_end_timeout) {
      timed_out = true;
      break;
    }
    ros::spinOnce();
    rate.sleep();
  }
  if (timed_out) {
    ROS_ERROR("Orbit didn't end in time. This is a failure");
    return false;
  } else {
    ROS_INFO("Base has stabilized!");
  }
  orbit_state_ = std::nullopt;
  // Hold where the orbit ended while switching back to offboard mode. Without a pose to hold, the mode switch would
  // send the robot to the origin of its map.
  if (!hold_still()) {
    return false;
  }
  return wait_for_mode(kOffboardMode);
}

std::optional<geometry_msgs::PoseStamped> QuadManipulator::target_in_map(
    const geometry_msgs::PoseStamped &target_pose) {
  // If no source frame is specified, assume it is in map frame.
  std::string source_frame = target_pose.header.frame_id;
  const std::string map_frame = get_qualified_frame(nh_, kMapFrame);
  if (source_frame == "") {
    source_frame = map_frame;
  }

  std::string err_msg;
  if (!tf_buffer_->canTransform(map_frame, source_frame, ros::Time(0), &err_msg)) {
    ROS_ERROR("Could not transform from %s to %s: %s", source_frame.c_str(), map_frame.c_str(), err_msg.c_str());
    return std::nullopt;
  }
  geometry_msgs::TransformStamped map_T_source = tf_buffer_->lookupTransform(map_frame, source_frame, ros::Time(0));
  Eigen::Affine3d map_T_source_eigen, source_T_target_eigen;
  tf::transformMsgToEigen(map_T_source.transform, map_T_source_eigen);
  tf::poseMsgToEigen(target_pose.pose, source_T_target_eigen);
  const Eigen::Affine3d map_T_target_eigen = map_T_source_eigen * source_T_target_eigen;
  geometry_msgs::PoseStamped map_T_target;
  tf::poseEigenToMsg(map_T_target_eigen, map_T_target.pose);
  map_T_target.header.frame_id = map_frame;
  return map_T_target;
}

bool QuadManipulator::go_to_home(const ros::Duration &timeout) {
  bool in_return_mode = wait_for_mode(kAutoLoiterMode) && wait_for_mode(kReturnHomeMode);
  if (in_return_mode) {
    ros::Rate rate(20.0);
    ros::Time start_time = ros::Time::now();
    ros::Time end_timeout = start_time + timeout;
    ROS_INFO("Waiting for landed status..");
    while (ros::ok() && !is_landed() && ros::Time::now() < end_timeout) {
      ros::spinOnce();
      rate.sleep();
    }
    if (is_landed()) {
      ROS_INFO("Robot landed. Waiting for disarm..");
      const bool disarmed = wait_for_armed(false);
      if (!disarmed) {
        ROS_ERROR("Robot didn't disarm. Consider not at home!");
        return false;
      }
      ros::Duration(2.0).sleep();
      return true;
    } else {
      ROS_ERROR("Robot didn't land. Could not reach home!");
      return false;
    }
  }
  return false;
}

bool QuadManipulator::disable_reco() {
  quad_manipulator_msgs::RecoCmd srv;
  srv.request.run = false;
  return reco_cmd_client_.call(srv) && srv.response.success;
}
bool QuadManipulator::enable_reco() {
  quad_manipulator_msgs::RecoCmd srv;
  srv.request.run = true;
  return reco_cmd_client_.call(srv) && srv.response.success;
}

bool QuadManipulator::compute_reco_results(const std::string &intro_msg) {
  quad_manipulator_msgs::RecoStats srv;
  if (reco_results_client_.call(srv)) {
    double accuracy = (double)srv.response.detected / (double)srv.response.total;
    ROS_INFO("%s", intro_msg.c_str());
    ROS_INFO("Detected/Total: %d/%d -> Accuracy: %lf", srv.response.detected, srv.response.total, accuracy);
    return true;
  }
  return false;
}

std::optional<KDL::JntArray> QuadManipulator::compute_ik(const geometry_msgs::PoseStamped &eef_pose,
                                                         const double &cartesian_tolerance) {
  std::string err_msg;
  const std::string arm_base_link_frame = get_qualified_frame(nh_, kArmBaseLinkFrame);
  if (!tf_buffer_->canTransform(arm_base_link_frame, eef_pose.header.frame_id, ros::Time(0), &err_msg)) {
    ROS_ERROR("Could not transform from %s to %s: %s", arm_base_link_frame.c_str(), eef_pose.header.frame_id.c_str(),
              err_msg.c_str());
    return std::nullopt;
  }
  geometry_msgs::TransformStamped arm_base_T_source =
      tf_buffer_->lookupTransform(arm_base_link_frame, eef_pose.header.frame_id, ros::Time(0));
  Eigen::Affine3d arm_base_T_source_eigen, source_T_goal_eigen;
  tf::transformMsgToEigen(arm_base_T_source.transform, arm_base_T_source_eigen);
  tf::poseMsgToEigen(eef_pose.pose, source_T_goal_eigen);
  const Eigen::Affine3d arm_base_T_goal = arm_base_T_source_eigen * source_T_goal_eigen;

  ROS_DEBUG("Trying to solve IK for: %s", ToString(arm_base_T_goal, kArmBaseLinkFrame).c_str());
  KDL::Frame arm_base_T_goal_kdl = to_kdl(arm_base_T_goal);

  KDL::JntArray q_out(eef_chain_->getNrOfJoints());
  KDL::JntArray q_init(eef_chain_->getNrOfJoints());
  int ret = ik_solver_->CartToJnt(q_init, arm_base_T_goal_kdl, q_out);
  ROS_DEBUG("IkSolver latest result: %s", ik_solver_->strError(ret));
  KDL::Frame p_out;
  fk_solver_->JntToCart(q_out, p_out);
  const Eigen::Affine3d source_T_achieved = arm_base_T_source_eigen.inverse() * from_kdl(p_out);
  ROS_DEBUG("Achieved pose: %s", ToString(source_T_achieved, kBaseLinkFrame).c_str());
  KDL::Twist delta_twist = KDL::diff(arm_base_T_goal_kdl, p_out);
  ROS_INFO("Computed IK: (%lf,%lf,%lf) with delta-twist: [(%lf,%lf,%lf), (%lf,%lf,%lf)]", q_out.data.x(),
           q_out.data.y(), q_out.data.z(), delta_twist.vel.x(), delta_twist.vel.y(), delta_twist.vel.z(),
           delta_twist.rot.x(), delta_twist.rot.y(), delta_twist.rot.z());
  const double cartesian_error = delta_twist.vel.Norm() + delta_twist.rot.Norm();
  if (cartesian_tolerance < cartesian_error) {
    ROS_ERROR("Found solution is exceeding cartesian tolerance: %lf < %lf", cartesian_tolerance, cartesian_error);
    return std::nullopt;
  }
  return q_out;
}

bool QuadManipulator::move_eef(const geometry_msgs::PoseStamped &eef_pose) {
  const std::optional<KDL::JntArray> ik_solution = compute_ik(eef_pose);
  if (ik_solution) {
    return move_manip(*ik_solution);
  } else {
    ROS_ERROR("Could not compute IK, hence cannot pick apple. Failing..");
    return false;
  }
}

bool QuadManipulator::wait_until_settled(const ros::Duration &timeout) {
  ros::Rate rate(20.0);
  const ros::Time end_time = ros::Time::now() + timeout;
  ros::Time settled_since;
  double dist = 0.0;
  double speed = 0.0;
  while (ros::ok() && ros::Time::now() < end_time) {
    ros::spinOnce();
    std::optional<geometry_msgs::PoseStamped> setpoint;
    {
      std::lock_guard<std::mutex> lock(hold_mutex_);
      setpoint = hold_setpoint_;
    }
    if (!setpoint) {
      ROS_ERROR("Cannot settle, no pose is being held!");
      return false;
    }
    const auto &target = setpoint->pose.position;
    const auto &current = local_pose_.pose.position;
    const auto &velocity = local_velocity_.twist.linear;
    dist = Eigen::Vector3d(current.x - target.x, current.y - target.y, current.z - target.z).norm();
    speed = Eigen::Vector3d(velocity.x, velocity.y, velocity.z).norm();
    const ros::Time now = ros::Time::now();
    if (dist > kSettledPositionTolerance || speed > kSettledVelocityTolerance) {
      settled_since = ros::Time();
    } else if (settled_since.isZero()) {
      settled_since = now;
    } else if ((now - settled_since).toSec() >= kSettledDuration) {
      ROS_INFO("Robot settled, %.1f cm from the target at %.2f m/s", 100.0 * dist, speed);
      return true;
    }
    rate.sleep();
  }
  ROS_ERROR("Robot could not settle, it is %.1f cm from the target at %.2f m/s", 100.0 * dist, speed);
  return false;
}

bool QuadManipulator::move_joints_once(const ros::Publisher &publisher, const std::vector<std::string> &joint_names,
                                       const std::vector<double> &desired, double duration) {
  trajectory_msgs::JointTrajectory trajectory;
  trajectory.joint_names = joint_names;
  trajectory.points.resize(1);
  trajectory.points[0].positions = desired;
  trajectory.points[0].time_from_start = ros::Duration(duration);
  publisher.publish(trajectory);
  ros::Rate rate(20.0);
  const ros::Time end_time = ros::Time::now() + ros::Duration(duration + 2.0);
  while (ros::ok() && !in_pose(joint_names, desired) && ros::Time::now() < end_time) {
    ros::spinOnce();
    rate.sleep();
  }
  return in_pose(joint_names, desired);
}

bool QuadManipulator::move_to_grab_configuration() {
  return move_joints_once(arm_control_pub_, kArmJointNames, kArmGrab, kArmMoveDuration);
}

geometry_msgs::PoseStamped QuadManipulator::get_standoff_pose(const geometry_msgs::PointStamped &apple, double yaw,
                                                              double distance) const {
  const Eigen::AngleAxisd rotation(yaw, Eigen::Vector3d::UnitZ());
  const Eigen::Vector3d position = Eigen::Vector3d(apple.point.x, apple.point.y, apple.point.z) -
                                   rotation * (servo_params_.grab_point + distance * Eigen::Vector3d::UnitX());
  geometry_msgs::PoseStamped pose;
  pose.header = apple.header;
  tf::poseEigenToMsg(Eigen::Affine3d(Eigen::Translation3d(position) * rotation), pose.pose);
  return pose;
}

Eigen::VectorXd QuadManipulator::get_arm_joints() const {
  Eigen::VectorXd joints(kArmJointNames.size());
  for (size_t i = 0; i < kArmJointNames.size(); i++) {
    joints(i) = joint_states_.at(kArmJointNames[i]);
  }
  return joints;
}

Eigen::Vector3d QuadManipulator::get_forward() const {
  Eigen::Quaterniond orientation;
  tf::quaternionMsgToEigen(local_pose_.pose.orientation, orientation);
  Eigen::Vector3d forward = orientation * Eigen::Vector3d::UnitX();
  forward.z() = 0.0;
  return forward.normalized();
}

bool QuadManipulator::can_servo() {
  return is_holding() && (!current_state_.armed || current_state_.mode == kOffboardMode);
}

std::optional<Eigen::Vector3d> QuadManipulator::get_hold_position() {
  std::lock_guard<std::mutex> lock(hold_mutex_);
  if (!hold_setpoint_) {
    return std::nullopt;
  }
  const auto &p = hold_setpoint_->pose.position;
  return Eigen::Vector3d(p.x, p.y, p.z);
}

bool QuadManipulator::set_hold_position(const Eigen::Vector3d &position) {
  std::lock_guard<std::mutex> lock(hold_mutex_);
  if (!hold_setpoint_) {
    return false;
  }
  tf::pointEigenToMsg(position, hold_setpoint_->pose.position);
  return true;
}

std::optional<AppleObservation> QuadManipulator::to_observation(const geometry_msgs::PointStamped &apple) {
  const std::string base_frame = get_qualified_frame(nh_, kBaseLinkFrame);
  const std::string map_frame = get_qualified_frame(nh_, kMapFrame);
  try {
    Eigen::Affine3d base_T_camera, map_T_base;
    // The camera is fixed to the base, so its position does not depend on PX4's estimate.
    tf::transformMsgToEigen(tf_buffer_->lookupTransform(base_frame, apple.header.frame_id, ros::Time(0)).transform,
                            base_T_camera);
    // Only the attitude of the robot is used, from the time of the image.
    tf::transformMsgToEigen(tf_buffer_->lookupTransform(map_frame, base_frame, apple.header.stamp).transform,
                            map_T_base);
    return AppleObservation{apple.header.stamp.toSec(),
                            base_T_camera * Eigen::Vector3d(apple.point.x, apple.point.y, apple.point.z),
                            map_T_base.linear()};
  } catch (const tf2::TransformException &e) {
    ROS_DEBUG("Cannot use an apple position yet: %s", e.what());
    return std::nullopt;
  }
}

std::optional<AppleObservation> QuadManipulator::take_observation() {
  for (size_t i = apples_.size(); i-- > 0;) {
    const auto observation = to_observation(apples_[i]);
    if (observation) {
      apples_.erase(apples_.begin(), apples_.begin() + i + 1);
      return observation;
    }
  }
  return std::nullopt;
}

ServoCommand QuadManipulator::servo_step(VisualServo &servo, const ros::Time &previous) {
  const ros::Time now = ros::Time::now();
  const ServoCommand command =
      servo.update(now.toSec(), take_observation(), arm_servo_->grab_point(get_arm_joints()));
  if (command.state == ServoState::APPROACHING || command.state == ServoState::READY) {
    const Eigen::VectorXd joints = arm_servo_->step(command.arm_target, (now - previous).toSec());
    trajectory_msgs::JointTrajectory trajectory;
    trajectory.joint_names = kArmJointNames;
    trajectory.points.resize(1);
    trajectory.points[0].positions.assign(joints.data(), joints.data() + joints.size());
    trajectory.points[0].time_from_start = ros::Duration(kArmStreamDuration);
    arm_control_pub_.publish(trajectory);
  }
  return command;
}

bool QuadManipulator::close_on_apple(VisualServo &servo) {
  servo.hold_base();
  trajectory_msgs::JointTrajectory trajectory;
  trajectory.joint_names = kGraspJointNames;
  trajectory.points.resize(1);
  trajectory.points[0].positions = kGripperGrab;
  trajectory.points[0].time_from_start = ros::Duration(kGripperCloseDuration);
  hand_control_pub_.publish(trajectory);

  // Once the apple is held it moves with the arm, so following it would never end. Stop before the fingers reach it.
  ros::Rate rate(kServoRate);
  const ros::Time start_time = ros::Time::now();
  ros::Time previous = start_time;
  while (ros::ok() && (ros::Time::now() - start_time).toSec() < kGripperCloseDuration + 2.0) {
    ros::spinOnce();
    if (in_pose(kGraspJointNames, kGripperGrab)) {
      return true;
    }
    bool following = true;
    for (const auto &name : kGraspJointNames) {
      following = following && std::abs(joint_states_[name]) > kFollowUntilFinger;
    }
    if (!following) {
      servo.freeze();
    } else {
      // If the fingers hide the apple, this keeps the last command.
      const ros::Time now = ros::Time::now();
      servo_step(servo, previous);
      previous = now;
    }
    rate.sleep();
  }
  ROS_ERROR("Failed to close gripper on the apple!");
  return false;
}

bool QuadManipulator::approach_apple(double &forward_travel, bool close, const ros::Duration &timeout) {
  forward_travel = 0.0;
  // Only use positions that arrive from now on.
  ros::spinOnce();
  apples_.clear();
  const auto start = get_hold_position();
  if (!start || !can_servo()) {
    ROS_ERROR("Cannot approach the apple, the robot is not holding its position!");
    return false;
  }
  const Eigen::Vector3d forward = get_forward();
  const ros::Time start_time = ros::Time::now();
  VisualServo servo(servo_params_, *start, std::atan2(forward.y(), forward.x()), start_time.toSec());
  arm_servo_->reset(get_arm_joints());

  ros::Rate rate(kServoRate);
  ros::Time previous = start_time;
  while (ros::ok()) {
    ros::spinOnce();
    const ros::Time now = ros::Time::now();
    if (now - start_time > timeout) {
      ROS_ERROR("Could not reach the apple in time!");
      return false;
    }
    if (!can_servo()) {
      ROS_ERROR("Robot stopped holding its position during the approach!");
      return false;
    }
    const ServoCommand command = servo_step(servo, previous);
    previous = now;
    forward_travel = servo.forward_travel();
    if (command.state == ServoState::LOST) {
      ROS_ERROR("Lost the apple!");
      return false;
    }
    if (!set_hold_position(command.base_setpoint)) {
      ROS_ERROR("Robot stopped holding its position during the approach!");
      return false;
    }
    if (command.state == ServoState::READY) {
      ROS_INFO("Grab point is %.1f cm from the apple, ready to close the gripper",
               100.0 * servo.grab_error().value_or(0.0));
      return !close || close_on_apple(servo);
    }
    if (servo.grab_error()) {
      ROS_INFO_THROTTLE(1.0, "Approaching: %.1f cm to go, grab point is %.1f cm from the apple",
                        100.0 * servo.standoff(), 100.0 * *servo.grab_error());
    }
    rate.sleep();
  }
  return false;
}

bool QuadManipulator::back_away(const Eigen::Vector3d &forward, double distance) {
  if (distance < kMinBackAwayDistance) {
    return true;
  }
  const auto setpoint = get_hold_position();
  if (!setpoint) {
    ROS_ERROR("Cannot back away, the robot is not holding its position!");
    return false;
  }
  ROS_INFO("Backing away by %.1f cm", 100.0 * distance);
  const auto travel = [this, &forward]() {
    const auto &p = local_pose_.pose.position;
    return -Eigen::Vector3d(p.x, p.y, p.z).dot(forward);
  };
  ros::spinOnce();
  const double start_travel = travel();
  const ros::Time start_time = ros::Time::now();
  const double duration = distance / kBackAwaySpeed;
  ros::Rate rate(kServoRate);
  while (ros::ok() && can_servo()) {
    ros::spinOnce();
    const double elapsed = (ros::Time::now() - start_time).toSec();
    if (!set_hold_position(*setpoint - std::min(kBackAwaySpeed * elapsed, distance) * forward)) {
      break;
    }
    if (elapsed >= duration) {
      if (travel() - start_travel > distance - kBackAwayTolerance) {
        return true;
      }
      if (elapsed > duration + kBackAwayTimeout) {
        break;
      }
    }
    rate.sleep();
  }
  ROS_ERROR("Robot could not back away!");
  return false;
}

bool QuadManipulator::pick_with_camera(const geometry_msgs::PoseStamped &standoff_pose) {
  if (!hold_still(standoff_pose)) {
    ROS_ERROR("Failed to hold still before approaching the apple!");
    return false;
  }
  if (!wait_until_settled()) {
    ROS_ERROR("Failed to settle before approaching the apple!");
    return false;
  }
  // The robot is still away from the tree here, so the arm can fold if any of these fail.
  bool success = open_gripper() && move_to_grab_configuration();
  if (!success) {
    ROS_ERROR("Failed to get ready for the approach!");
  } else {
    const Eigen::Vector3d forward = get_forward();
    double forward_travel = 0.0;
    success = approach_apple(forward_travel, true);
    if (!back_away(forward, forward_travel)) {
      ROS_ERROR("Keeping the arm out, since folding it could hit the tree!");
      return false;
    }
  }
  if (!move_joints_once(arm_control_pub_, kArmJointNames, kArmZero, kArmMoveDuration)) {
    ROS_ERROR("Failed to fold the arm after approaching the apple!");
    success = false;
  }
  if (!success) {
    ROS_INFO("Closing gripper as pick failure recovery.");
    close_gripper();
  }
  return success;
}

bool QuadManipulator::pick(const geometry_msgs::PoseStamped &base_pose, const geometry_msgs::PoseStamped &eef_pose) {
  // Hold robot still before computing IK. The hold continues after this returns, until the next base move.
  if (!hold_still(base_pose)) {
    ROS_ERROR("Failed to hold still in pick action!");
    return false;
  }
  if (!wait_until_settled()) {
    ROS_ERROR("Failed to settle in pick action!");
    return false;
  }
  enum FailState { GRIPPER_OPEN, ARM_MOVED, NO_FAIL, NO_ACTION_NEEDED };
  FailState failure_state = FailState::NO_FAIL;
  if (!open_gripper()) {
    ROS_ERROR("Failed to open gripper in pick action!");
    failure_state = FailState::GRIPPER_OPEN;
  } else if (!move_eef(eef_pose)) {
    failure_state = FailState::ARM_MOVED;
    ROS_ERROR("Failed to move the end effector in pick action!");
  } else if (!close_gripper()) {
    failure_state = FailState::ARM_MOVED;
    ROS_ERROR("Failed to close gripper in pick action!");
  } else if (!move_manip(kArmZero)) {
    failure_state = FailState::ARM_MOVED;
    ROS_ERROR("Failed to move arm to 0-state in pick action!");
  }
  switch (failure_state) {
    case FailState::ARM_MOVED: {
      ROS_INFO("Resetting arms.");
      move_manip(kArmZero);
    }
    // intentional fallback.
    case FailState::GRIPPER_OPEN: {
      ROS_INFO("Closing gripper as pick failure recovery.");
      close_gripper();
      return false;
    }
    case FailState::NO_ACTION_NEEDED: {
      return false;
    }
    default:
      break;
  }
  return true;
}

bool QuadManipulator::dispose(const std::optional<Eigen::Vector2d> &basket) {
  // Specify 10 seconds of settling time.
  if (!takeoff(0.8, 10.0)) {
    ROS_ERROR("Failed to takeoff as a pre-dispose action!");
    return false;
  }
  geometry_msgs::PoseStamped reverse_a_bit;
  reverse_a_bit.header.frame_id = get_qualified_frame(nh_, kBaseFootprintFrame);
  reverse_a_bit.pose.position.x = -0.2;
  reverse_a_bit.pose.position.z = 0.3;
  reverse_a_bit.pose.orientation.w = 1.0;
  // Resolve this once, since the target is relative to the moving robot.
  auto map_T_reverse = target_in_map(reverse_a_bit);
  if (map_T_reverse && basket) {
    // Keep the height and heading, but move so that the fruit, held at the grab point, is released above the basket.
    geometry_msgs::PointStamped basket_point;
    basket_point.header.frame_id = "earth";
    basket_point.point.x = basket->x();
    basket_point.point.y = basket->y();
    geometry_msgs::PoseStamped basket_pose;
    basket_pose.header = basket_point.header;
    basket_pose.pose.position = basket_point.point;
    basket_pose.pose.orientation.w = 1.0;
    const auto map_T_basket = target_in_map(basket_pose);
    if (!map_T_basket) {
      ROS_ERROR("Cannot find the basket in the map frame!");
      return false;
    }
    const Eigen::VectorXd dispose_joints =
        Eigen::Map<const Eigen::VectorXd>(kArmDisposeFromAir.data(), kArmDisposeFromAir.size());
    const Eigen::Vector3d release = arm_servo_->grab_point(dispose_joints);
    Eigen::Quaterniond orientation;
    tf::quaternionMsgToEigen(map_T_reverse->pose.orientation, orientation);
    const Eigen::Vector3d release_in_map = orientation * release;
    map_T_reverse->pose.position.x = map_T_basket->pose.position.x - release_in_map.x();
    map_T_reverse->pose.position.y = map_T_basket->pose.position.y - release_in_map.y();
    ROS_INFO("Releasing %.3f m in front of the base, above the basket at (%.3f, %.3f)", release.x(), basket->x(),
             basket->y());
  }
  if (!map_T_reverse || !move_base(*map_T_reverse, 0.065)) {
    ROS_ERROR("Failed to go to home as a pre-dispose action!");
    return false;
  }
  if (!hold_still(*map_T_reverse)) {
    ROS_ERROR("Failed to hold still in dispose action!");
    return false;
  }
  if (!move_manip(kArmDisposeFromAir)) {
    ROS_ERROR("Could not move arm to dispose configuration!");
    return false;
  }
  if (!open_gripper()) {
    ROS_ERROR("Could not open grippers in dispose action!");
    return false;
  }
  if (!close_gripper(kGripperFullClose)) {
    ROS_ERROR("Could not close grippers in dispose action!");
    return false;
  }
  if (!move_manip(kArmZero)) {
    ROS_ERROR("Could not move arm to 0-state in dispose action!");
    return false;
  }
  return true;
}

bool QuadManipulator::return_and_land(double altitude) {
  if (!takeoff(altitude, 2.0)) {
    ROS_ERROR("Failed to climb before returning!");
    return false;
  }
  // The map frame starts where the robot took off.
  geometry_msgs::PoseStamped start;
  start.pose.position.z = altitude;
  start.pose.orientation = local_pose_.pose.orientation;
  if (!move_base(start, 0.1, 2.0)) {
    ROS_ERROR("Failed to return to the start!");
    return false;
  }
  return land_and_disarm();
}

bool QuadManipulator::land_and_disarm() {
  if (!land()) {
    ROS_ERROR("Failed to land!");
    return false;
  }
  if (!wait_for_armed(false)) {
    ROS_ERROR("Failed to disarm after landing!");
    return false;
  }
  return true;
}

bool QuadManipulator::follow_path(const std::vector<Eigen::Vector3d> &points) {
  // A setpoint further ahead than this makes PX4 cut corners and overshoot.
  constexpr double kSpacing = 0.3;
  // Move on to the next setpoint before reaching this one, so that the robot keeps moving.
  constexpr double kPassingTolerance = 0.25;
  constexpr double kFinalTolerance = 0.1;
  constexpr double kFinalSettling = 2.0;
  if (points.empty()) {
    return true;
  }
  geometry_msgs::PoseStamped setpoint;
  setpoint.header.frame_id = kEarthFrame;
  setpoint.pose.orientation = local_pose_.pose.orientation;
  auto go = [this, &setpoint](const Eigen::Vector3d &point, double tolerance, double settling) {
    tf::pointEigenToMsg(point, setpoint.pose.position);
    return move_base(setpoint, tolerance, settling);
  };
  if (!go(points.front(), kFinalTolerance, 0.0)) {
    return false;
  }
  for (size_t k = 1; k < points.size(); ++k) {
    const Eigen::Vector3d segment = points[k] - points[k - 1];
    const int steps = std::max(1, static_cast<int>(std::ceil(segment.norm() / kSpacing)));
    for (int step = 1; step <= steps; ++step) {
      const bool last = k + 1 == points.size() && step == steps;
      if (!go(points[k - 1] + segment * (static_cast<double>(step) / steps), last ? kFinalTolerance : kPassingTolerance,
              last ? kFinalSettling : 0.0)) {
        return false;
      }
    }
  }
  return true;
}

bool QuadManipulator::hold_still(std::optional<geometry_msgs::PoseStamped> pose) {
  geometry_msgs::PoseStamped msg;
  if (pose) {
    msg = *pose;
  } else {
    msg.header.frame_id = get_qualified_frame(nh_, kBaseLinkFrame);
    msg.pose.orientation.w = 1.0;
  }
  const auto map_T_hold = target_in_map(msg);
  if (!map_T_hold) {
    return false;
  }
  ROS_INFO("Holding pose: %s", ToString(*map_T_hold).c_str());
  std::lock_guard<std::mutex> lock(hold_mutex_);
  hold_setpoint_ = map_T_hold;
  local_pos_pub_.publish(*hold_setpoint_);
  return true;
}

void QuadManipulator::unhold_still() {
  std::lock_guard<std::mutex> lock(hold_mutex_);
  hold_setpoint_ = std::nullopt;
}

bool QuadManipulator::is_holding() {
  std::lock_guard<std::mutex> lock(hold_mutex_);
  return hold_setpoint_.has_value();
}

void QuadManipulator::stream_hold_setpoint() {
  // Use wall time, so that this thread can still be joined if simulation time stops.
  ros::WallRate rate(20.0);
  while (ros::ok() && !stop_hold_thread_) {
    {
      std::lock_guard<std::mutex> lock(hold_mutex_);
      if (hold_setpoint_) {
        local_pos_pub_.publish(*hold_setpoint_);
      }
    }
    rate.sleep();
  }
}

std::optional<Eigen::Affine3d> QuadManipulator::express_in_earth(const geometry_msgs::PoseStamped &pose,
                                                                 bool should_invert) {
  std::string err_msg;
  if (!tf_buffer_->canTransform(kEarthFrame, pose.header.frame_id, ros::Time(0), &err_msg)) {
    ROS_ERROR("Could not transform from %s to %s: %s", kEarthFrame, pose.header.frame_id.c_str(), err_msg.c_str());
    return std::nullopt;
  }
  geometry_msgs::TransformStamped earth_T_source =
      tf_buffer_->lookupTransform(kEarthFrame, pose.header.frame_id, ros::Time(0));
  Eigen::Affine3d earth_T_source_eigen, source_T_pose_eigen;
  tf::transformMsgToEigen(earth_T_source.transform, earth_T_source_eigen);
  tf::poseMsgToEigen(pose.pose, source_T_pose_eigen);
  const Eigen::Affine3d earth_R_source = Eigen::Affine3d(earth_T_source_eigen.linear());
  const Eigen::Affine3d source_T_pose_in_earth = earth_R_source * source_T_pose_eigen;
  if (should_invert) {
    return earth_R_source * source_T_pose_in_earth.inverse() * earth_R_source.inverse();
  } else {
    return source_T_pose_in_earth;
  }
}