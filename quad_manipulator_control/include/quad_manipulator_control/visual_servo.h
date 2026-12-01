#pragma once
#include <memory>
#include <optional>

#include <Eigen/Geometry>
#include <kdl/chain.hpp>
#include <kdl/chainfksolverpos_recursive.hpp>
#include <kdl/chainjnttojacsolver.hpp>
#include <kdl/jntarray.hpp>

/**
 * @brief Visual servoing with the camera on the body of the drone. These classes do not use ROS, so that they can be
 * tested offline.
 *
 * The camera does not move with the arm. The arm therefore only has to reach the position that the camera reports,
 * while moving the base closes the visual feedback loop. The base loop is slow, since PX4 responds in about 1 s.
 */

struct ServoParams {
  // Where the apple's centre is in base_link when it is grabbed with the arm in its nominal grab pose.
  Eigen::Vector3d grab_point{0.2465, 0.0016, -0.1342};

  // Base corrections, which are integrated into the position setpoint.
  double base_gain = 0.3;        // in 1/s
  double max_base_speed = 0.03;  // in m/s, without the approach
  // Moves the setpoint by this share of the error as well, on top of the integrated corrections. The estimated velocity
  // of PX4 drifts, so it moves the base faster than integrating alone can correct.
  double base_proportional_gain = 1.0;
  double max_proportional_offset = 0.06;  // in meters
  // Limits how fast that offset changes, so that a wrong position from the camera does not move the setpoint at once.
  // It must be faster than the drift.
  double max_proportional_speed = 0.08;  // in m/s
  double approach_speed = 0.03;  // in m/s
  // The approach slows down with the remaining distance. PX4 lags behind a moving setpoint and the base correction
  // integrates that lag, so stopping suddenly would make the base go too far.
  double approach_slowdown = 0.15;     // in 1/s
  double min_approach_speed = 0.005;  // in m/s
  // The base only approaches while its errors are below these, in meters.
  double max_approach_side_error = 0.02;
  double max_approach_forward_error = 0.05;
  // Smaller, so that the approach does not push the base forward when it is already too close to the apple.
  double max_approach_ahead_error = 0.015;
  // Limits of the setpoint from where it starts, in meters.
  double max_forward_travel = 0.7;
  double max_side_travel = 0.2;
  double min_height = 0.25;  // of the setpoint, in meters in map frame

  // How far the arm can move the grab point from its nominal position, in meters.
  double max_arm_correction = 0.03;
  // The arm is almost stretched forward in its nominal pose, so it cannot reach much further that way.
  double max_arm_forward_correction = 0.01;

  // The first position of the apple must be within these, in meters.
  double max_start_distance = 0.7;
  double max_start_side_error = 0.15;
  // A larger jump is another apple, in meters.
  double max_jump = 0.08;
  // Older positions are not used, in seconds.
  double max_age = 0.3;
  // In seconds. Must be shorter than lost_timeout of the apple tracker, which can then pick another apple.
  double lost_timeout = 0.8;
  double search_timeout = 5.0;  // in seconds

  // The grab point must stay this close to the apple for this long before closing the gripper.
  double ready_distance = 0.01;  // in meters
  double ready_duration = 0.5;   // in seconds
  // The apple must not move more than this relative to the base in that time, in meters.
  double ready_max_motion = 0.015;
};

struct AppleObservation {
  double stamp;                   // of the image, in seconds
  Eigen::Vector3d apple_in_base;  // in meters
  Eigen::Matrix3d map_R_base;     // attitude of the base when the image was taken
};

enum class ServoState { SEARCHING, APPROACHING, READY, LOST };

struct ServoCommand {
  ServoState state;
  Eigen::Vector3d base_setpoint;  // in map frame
  Eigen::Vector3d arm_target;     // of the grab point, in base_link
};

/**
 * @brief Computes where the base and the grab point of the arm should go.
 */
class VisualServo {
 public:
  /**
   * @param start_setpoint Current position setpoint of the base in map frame.
   * @param yaw Yaw of the base in map frame.
   * @param now Current time in seconds.
   */
  VisualServo(const ServoParams &params, const Eigen::Vector3d &start_setpoint, double yaw, double now);

  /**
   * @brief Updates the commands. Call this at a steady rate.
   * @param observation New position of the apple, if there is one.
   * @param grab_point Position of the grab point in base_link, from the measured joints.
   */
  ServoCommand update(double now, const std::optional<AppleObservation> &observation,
                      const Eigen::Vector3d &grab_point);

  /** @brief Stops moving the base, the arm still follows the apple. Call this when the gripper starts to close. */
  void hold_base() { hold_base_ = true; }

  /**
   * @brief Stops all corrections. Call this before the fingers touch the apple. Once it is held, the apple moves
   * with the arm, so correcting for its position would never end.
   */
  void freeze() { frozen_ = true; }

  /** @returns How far the setpoint moved forward from where it started, in meters. */
  double forward_travel() const;

  /** @returns Forward direction of the base in map frame, without its tilt. */
  Eigen::Vector3d forward() const { return map_R_level_.col(0); }

  /** @returns Distance of the apple from the grab point at the last update, if it was seen recently. */
  std::optional<double> grab_error() const { return grab_error_; }

  /** @returns Remaining distance of the approach in meters. */
  double standoff() const { return standoff_; }

 private:
  bool accept(const AppleObservation &observation);
  Eigen::Vector3d limit_setpoint(const Eigen::Vector3d &setpoint) const;

  const ServoParams params_;
  const Eigen::Vector3d start_setpoint_;
  const Eigen::Matrix3d map_R_level_;  // Only yaw.
  const double start_time_;
  double last_update_;
  ServoCommand command_;
  Eigen::Vector3d integrated_setpoint_;  // Without the proportional offset.
  Eigen::Vector3d proportional_offset_ = Eigen::Vector3d::Zero();  // in the heading of the base
  bool hold_base_ = false;
  bool frozen_ = false;

  std::optional<AppleObservation> last_observation_;
  Eigen::Vector3d apple_in_level_ = Eigen::Vector3d::Zero();
  double standoff_ = 0.0;
  std::optional<double> grab_error_;
  std::optional<double> ready_since_;
  Eigen::Vector3d ready_apple_ = Eigen::Vector3d::Zero();
};

struct ArmServoParams {
  double max_joint_speed = 0.4;       // in rad/s
  double max_joint_correction = 0.6;  // from the nominal grab pose, in rad
  double damping = 0.02;              // in meters, limits joint motion near singularities
  double gain = 5.0;                  // in 1/s
};

/**
 * @brief Moves the joints of the arm in small steps to bring its grab point to a target.
 * Only the position is matched, since 3 joints cannot also keep the orientation.
 */
class ArmServo {
 public:
  /**
   * @param chain Chain from any frame that is fixed to the base of the drone to the grab point.
   * @param nominal Joints of the nominal grab pose.
   * @param lower Lower joint limits.
   * @param upper Upper joint limits.
   */
  ArmServo(const KDL::Chain &chain, const Eigen::VectorXd &nominal, const Eigen::VectorXd &lower,
           const Eigen::VectorXd &upper, const ArmServoParams &params = ArmServoParams());

  /** @returns Position of the grab point in the first frame of the chain. */
  Eigen::Vector3d grab_point(const Eigen::VectorXd &joints);

  /** @brief Sets the joints that the next step starts from. */
  void reset(const Eigen::VectorXd &joints) { joints_ = joints; }

  /**
   * @brief Takes one step from the last commanded joints.
   * @param target Target of the grab point in the first frame of the chain.
   * @param dt Duration of the step in seconds.
   * @returns The new joint command.
   */
  Eigen::VectorXd step(const Eigen::Vector3d &target, double dt);

 private:
  KDL::Chain chain_;  // The solvers keep a reference to this.
  KDL::ChainFkSolverPos_recursive fk_solver_;
  KDL::ChainJntToJacSolver jacobian_solver_;
  const Eigen::VectorXd lower_;
  const Eigen::VectorXd upper_;
  const ArmServoParams params_;
  Eigen::VectorXd joints_;
};
