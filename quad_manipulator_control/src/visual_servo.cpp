#include <quad_manipulator_control/visual_servo.h>

#include <algorithm>
#include <cmath>

namespace {
// Longer gaps between updates count as this long, in seconds.
constexpr double kMaxTimeStep = 0.1;

Eigen::Vector3d limit_norm(const Eigen::Vector3d &v, double max_norm) {
  const double norm = v.norm();
  return norm > max_norm ? Eigen::Vector3d(v * (max_norm / norm)) : v;
}
}  // namespace

VisualServo::VisualServo(const ServoParams &params, const Eigen::Vector3d &start_setpoint, double yaw, double now)
    : params_(params),
      start_setpoint_(start_setpoint),
      map_R_level_(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix()),
      start_time_(now),
      last_update_(now),
      command_{ServoState::SEARCHING, start_setpoint, params.grab_point},
      integrated_setpoint_(start_setpoint) {}

double VisualServo::forward_travel() const { return (command_.base_setpoint - start_setpoint_).dot(forward()); }

bool VisualServo::accept(const AppleObservation &observation) {
  if (!observation.apple_in_base.allFinite() || !observation.map_R_base.allFinite()) {
    return false;
  }
  if (last_observation_ && observation.stamp <= last_observation_->stamp) {
    return false;
  }
  // Remove the tilt of the base. Otherwise tilting looks like the apple moved, and correcting for that tilts it more.
  const Eigen::Vector3d apple = map_R_level_.transpose() * observation.map_R_base * observation.apple_in_base;
  if (last_observation_) {
    if ((apple - apple_in_level_).norm() > params_.max_jump) {
      return false;
    }
  } else {
    const Eigen::Vector3d error = apple - params_.grab_point;
    if (error.x() > params_.max_start_distance || error.x() < -params_.max_arm_correction ||
        error.tail<2>().norm() > params_.max_start_side_error) {
      return false;
    }
    standoff_ = std::max(0.0, error.x());
  }
  apple_in_level_ = apple;
  last_observation_ = observation;
  return true;
}

Eigen::Vector3d VisualServo::limit_setpoint(const Eigen::Vector3d &setpoint) const {
  Eigen::Vector3d travel = map_R_level_.transpose() * (setpoint - start_setpoint_);
  travel.x() = std::clamp(travel.x(), -params_.max_side_travel, params_.max_forward_travel);
  travel.y() = std::clamp(travel.y(), -params_.max_side_travel, params_.max_side_travel);
  travel.z() = std::clamp(travel.z(), -params_.max_side_travel, params_.max_side_travel);
  Eigen::Vector3d limited = start_setpoint_ + map_R_level_ * travel;
  // Do not climb if the start is already lower.
  limited.z() = std::max(limited.z(), std::min(params_.min_height, start_setpoint_.z()));
  return limited;
}

ServoCommand VisualServo::update(double now, const std::optional<AppleObservation> &observation,
                                 const Eigen::Vector3d &grab_point) {
  const double dt = std::clamp(now - last_update_, 0.0, kMaxTimeStep);
  last_update_ = now;
  // A lost apple stays lost, since the tracker can come back with another one.
  if (frozen_ || command_.state == ServoState::LOST) {
    return command_;
  }
  if (observation) {
    accept(*observation);
  }
  grab_error_ = std::nullopt;
  if (!last_observation_) {
    if (now - start_time_ > params_.search_timeout) {
      command_.state = ServoState::LOST;
    }
    return command_;
  }
  const double age = now - last_observation_->stamp;
  if (age > params_.max_age) {
    // Keep the last commands, the apple may come back.
    ready_since_ = std::nullopt;
    command_.state = age > params_.lost_timeout ? ServoState::LOST : ServoState::APPROACHING;
    return command_;
  }

  // Base: keep the apple at the grab point of the nominal arm pose, plus what is left of the approach.
  if (!hold_base_) {
    Eigen::Vector3d error = apple_in_level_ - params_.grab_point - standoff_ * Eigen::Vector3d::UnitX();
    Eigen::Vector3d velocity = limit_norm(params_.base_gain * error, params_.max_base_speed);
    if (error.tail<2>().norm() < params_.max_approach_side_error &&
        error.x() < params_.max_approach_forward_error && error.x() > -params_.max_approach_ahead_error) {
      const double speed =
          std::clamp(params_.approach_slowdown * standoff_, params_.min_approach_speed, params_.approach_speed);
      const double step = std::min(speed * dt, standoff_);
      standoff_ -= step;
      error.x() += step;
      integrated_setpoint_ += step * forward();
    }
    integrated_setpoint_ = limit_setpoint(integrated_setpoint_ + map_R_level_ * velocity * dt);
    const Eigen::Vector3d offset = limit_norm(params_.base_proportional_gain * error, params_.max_proportional_offset);
    proportional_offset_ += limit_norm(offset - proportional_offset_, params_.max_proportional_speed * dt);
    command_.base_setpoint = limit_setpoint(integrated_setpoint_ + map_R_level_ * proportional_offset_);
  }

  // Arm: correct what the base has not corrected yet, up to a limit.
  const Eigen::Matrix3d base_R_level = last_observation_->map_R_base.transpose() * map_R_level_;
  const Eigen::Vector3d target =
      last_observation_->apple_in_base - base_R_level * (standoff_ * Eigen::Vector3d::UnitX());
  Eigen::Vector3d correction = limit_norm(target - params_.grab_point, params_.max_arm_correction);
  correction.x() = std::min(correction.x(), params_.max_arm_forward_correction);
  command_.arm_target = params_.grab_point + correction;

  grab_error_ = (last_observation_->apple_in_base - grab_point).norm();
  command_.state = ServoState::APPROACHING;
  if (standoff_ > 0.0 || *grab_error_ > params_.ready_distance ||
      (ready_since_ && (apple_in_level_ - ready_apple_).norm() > params_.ready_max_motion)) {
    ready_since_ = std::nullopt;
  } else if (!ready_since_) {
    ready_since_ = now;
    ready_apple_ = apple_in_level_;
  } else if (now - *ready_since_ >= params_.ready_duration) {
    command_.state = ServoState::READY;
  }
  return command_;
}

ArmServo::ArmServo(const KDL::Chain &chain, const Eigen::VectorXd &nominal, const Eigen::VectorXd &lower,
                   const Eigen::VectorXd &upper, const ArmServoParams &params)
    : chain_(chain),
      fk_solver_(chain_),
      jacobian_solver_(chain_),
      lower_(lower.cwiseMax((nominal.array() - params.max_joint_correction).matrix())),
      upper_(upper.cwiseMin((nominal.array() + params.max_joint_correction).matrix())),
      params_(params),
      joints_(nominal) {}

Eigen::Vector3d ArmServo::grab_point(const Eigen::VectorXd &joints) {
  KDL::JntArray q(chain_.getNrOfJoints());
  q.data = joints;
  KDL::Frame frame;
  fk_solver_.JntToCart(q, frame);
  return Eigen::Vector3d(frame.p.x(), frame.p.y(), frame.p.z());
}

Eigen::VectorXd ArmServo::step(const Eigen::Vector3d &target, double dt) {
  dt = std::clamp(dt, 0.0, kMaxTimeStep);
  KDL::JntArray q(chain_.getNrOfJoints());
  q.data = joints_;
  KDL::Jacobian jacobian(chain_.getNrOfJoints());
  jacobian_solver_.JntToJac(q, jacobian);
  const Eigen::MatrixXd j = jacobian.data.topRows(3);
  const Eigen::Vector3d error = target - grab_point(joints_);
  // Damped least squares does not jump to another arm configuration.
  const Eigen::Matrix3d damped = j * j.transpose() + std::pow(params_.damping, 2) * Eigen::Matrix3d::Identity();
  Eigen::VectorXd velocity = params_.gain * j.transpose() * damped.ldlt().solve(error);
  const double fastest = velocity.cwiseAbs().maxCoeff();
  if (!std::isfinite(fastest)) {
    return joints_;
  }
  // Slow all joints down together to keep the direction.
  if (fastest > params_.max_joint_speed) {
    velocity *= params_.max_joint_speed / fastest;
  }
  joints_ = (joints_ + velocity * dt).cwiseMax(lower_).cwiseMin(upper_);
  return joints_;
}
