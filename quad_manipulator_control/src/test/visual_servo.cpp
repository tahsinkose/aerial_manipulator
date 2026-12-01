#include <gtest/gtest.h>

#include <quad_manipulator_control/visual_servo.h>

#include <algorithm>
#include <cmath>
#include <deque>
#include <random>

namespace {
constexpr double kDt = 0.05;
// From the closing speed and the finger angles in the parked grabs. Corrections stop at 0.62 rad, after 0.45 s. The
// latest apple was attached at 0.50 rad, after 0.75 s.
constexpr double kFollowTime = 0.45;   // in seconds
constexpr double kClosingTime = 0.8;   // in seconds
constexpr double kFingerReach = 0.05;  // in meters, the apple is within reach of the fingers when it is closer
const ServoParams kParams;

Eigen::Matrix3d attitude(double roll, double pitch, double yaw) {
  return (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
          Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
      .toRotationMatrix();
}

struct Scenario {
  double yaw = 0.0;
  double delay = 0.06;                                          // of the images, in seconds
  double response = 1.0;                                        // of the position control, in seconds
  Eigen::Vector3d start_error = Eigen::Vector3d::Zero();        // in the heading of the base
  Eigen::Vector3d offset = Eigen::Vector3d(0.03, -0.03, -0.04);  // steady error of the position control
  double drift = 0.015;                                         // amplitude of the estimate's drift, in meters
  double drift_speed = 1.0;                                     // scales how fast it drifts
  double tilt_error = 0.0;                                      // error of the estimated pitch, in rad
  double dropout = 0.1;                                         // share of missed images
  Eigen::Vector3d bias = Eigen::Vector3d(0.001, 0.0, 0.0035);   // of the tracker
};

struct Result {
  ServoState state = ServoState::SEARCHING;
  double time = 0.0;
  double error = 0.0;        // true distance of the grab point from the apple when ready
  double closed_error = 0.0;  // largest, from then until the apple is attached
  double grab_past = -1.0;   // how far the grab point went past the apple
  double grab_side = 0.0;    // largest sideways or vertical error of the grab point within reach of the fingers
  double closest = 1.0;      // smallest true forward distance of the base from the grab position, until ready
  double closest_closing = 1.0;  // same, while the gripper closes and the base setpoint does not move
  double max_side = 0.0;     // largest true sideways error in the last 5 cm of the approach
};

// Simulates the base, the arm, the camera and their delays around the compiled controller.
Result simulate(const Scenario &s, unsigned seed = 1) {
  std::mt19937 rng(seed);
  std::normal_distribution<double> noise(0.0, 0.001);
  std::uniform_real_distribution<double> uniform(0.0, 1.0);
  const Eigen::Matrix3d heading = attitude(0.0, 0.0, s.yaw);
  const Eigen::Vector3d apple(1.0, -2.0, 0.224);
  const Eigen::Vector3d goal = apple - heading * kParams.grab_point;
  Eigen::Vector3d setpoint = goal - heading * Eigen::Vector3d(0.45, 0.0, 0.0);
  Eigen::Vector3d position = setpoint + heading * s.start_error;
  // The setpoint starts where it already holds the base at this position.
  setpoint = position + s.offset;
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  Eigen::Vector3d grab_point = kParams.grab_point;
  VisualServo servo(kParams, setpoint, s.yaw, 0.0);
  std::deque<std::pair<double, AppleObservation>> images;
  Result r;
  std::optional<double> ready_time;
  constexpr int kSubsteps = 10;
  for (int i = 0; i < 1800; ++i) {
    const double t = i * kDt;
    // Accelerating tilts the base. The steady tilt is there without any acceleration.
    const double phase = s.drift_speed * t;
    const Eigen::Vector3d drift = s.drift * Eigen::Vector3d(std::sin(0.7 * phase), std::sin(0.5 * phase + 1.0),
                                                            std::sin(0.6 * phase + 2.0));
    const Eigen::Vector3d wanted = (setpoint - s.offset - position - drift) / s.response;
    const Eigen::Vector3d acceleration = (wanted - velocity) / 0.35;
    const Eigen::Vector3d in_heading = heading.transpose() * acceleration;
    const double pitch = 0.02 + std::clamp(in_heading.x() / 9.8, -0.3, 0.3);
    const double roll = -0.02 - std::clamp(in_heading.y() / 9.8, -0.3, 0.3);
    const Eigen::Matrix3d map_R_base = attitude(roll, pitch, s.yaw);
    const Eigen::Vector3d true_apple = map_R_base.transpose() * (apple - position);
    if (uniform(rng) >= s.dropout) {
      AppleObservation o;
      o.stamp = t;
      o.apple_in_base = true_apple + s.bias + Eigen::Vector3d(noise(rng), noise(rng), noise(rng));
      o.map_R_base = attitude(roll, pitch + s.tilt_error, s.yaw);
      images.emplace_back(t + s.delay, o);
    }
    std::optional<AppleObservation> seen;
    while (!images.empty() && images.front().first <= t) {
      seen = images.front().second;
      images.pop_front();
    }
    const ServoCommand command = servo.update(t, seen, grab_point);
    setpoint = command.base_setpoint;
    const Eigen::Vector3d left = heading.transpose() * (goal - position);
    // Being ready can end while the gripper closes.
    r.state = ready_time ? ServoState::READY : command.state;
    const Eigen::Vector3d grab_error = true_apple - grab_point;
    if (ready_time) {
      r.closed_error = std::max(r.closed_error, grab_error.norm());
      if (t - *ready_time >= kClosingTime) {
        break;
      }
    } else {
      r.error = grab_error.norm();
      r.time = t;
    }
    r.grab_past = std::max(r.grab_past, -grab_error.x());
    if (grab_error.x() < kFingerReach) {
      r.grab_side = std::max(r.grab_side, grab_error.tail<2>().norm());
    }
    double &closest = ready_time ? r.closest_closing : r.closest;
    closest = std::min(closest, left.x());
    if (left.x() < 0.05) {
      r.max_side = std::max(r.max_side, left.tail<2>().norm());
    }
    if (r.state == ServoState::LOST) {
      break;
    }
    if (r.state == ServoState::READY && !ready_time) {
      // Same as close_on_apple().
      ready_time = t;
      servo.hold_base();
    }
    if (ready_time && t - *ready_time >= kFollowTime) {
      servo.freeze();
    }
    for (int k = 0; k < kSubsteps; ++k) {
      const double h = kDt / kSubsteps;
      const Eigen::Vector3d v = (setpoint - s.offset - position - drift) / s.response;
      velocity += (v - velocity) / 0.35 * h;
      position += velocity * h;
      Eigen::Vector3d arm = (command.arm_target - grab_point) / 0.2;
      if (arm.norm() > 0.08) {
        arm *= 0.08 / arm.norm();
      }
      grab_point += arm * h;
    }
  }
  return r;
}

AppleObservation observe(double stamp, const Eigen::Vector3d &apple, double yaw = 0.0) {
  return AppleObservation{stamp, apple, attitude(0.0, 0.0, yaw)};
}

KDL::Chain make_chain() {
  // Same values as in quad_manipulator_sim.xacro, plus the grab point in front of arm_eef.
  using KDL::Frame;
  using KDL::Joint;
  using KDL::Rotation;
  using KDL::Vector;
  const auto revolute = [](const std::string &name, const Frame &f) {
    return Joint(name, f.p, f.M * Vector(0, 0, 1), Joint::RotAxis);
  };
  const Frame j1(Rotation::Identity(), Vector(0, 0, 0.02075));
  const Frame j2(Rotation::RPY(1.57, -0.523598775598296, -1.57), Vector(0, 0, 0.03));
  const Frame j3(Rotation::RPY(0, 0, -0.523598775598296), Vector(0.139825, 0, 0));
  KDL::Chain chain;
  chain.addSegment(KDL::Segment("arm_link_1", revolute("arm_joint_1", j1), j1));
  chain.addSegment(KDL::Segment("arm_link_2", revolute("arm_joint_2", j2), j2));
  chain.addSegment(KDL::Segment("arm_link_3", revolute("arm_joint_3", j3), j3));
  chain.addSegment(KDL::Segment("grab", Joint(Joint::None), Frame(Vector(-0.201, 0.001, -0.002))));
  return chain;
}

const Eigen::Vector3d kNominal(0.0, 2.10, -1.85);

ArmServo make_arm() {
  return ArmServo(make_chain(), kNominal, Eigen::Vector3d(-3.14, -3.14, -5.19), Eigen::Vector3d(3.14, 3.14, 0.0));
}

Eigen::Isometry3d base_T_arm() {
  Eigen::Isometry3d t = Eigen::Isometry3d::Identity();
  t.linear() = attitude(-3.1416, 0.0, 1.57);
  t.translation() = Eigen::Vector3d(-0.07, 0.0, -0.063);
  return t;
}
}  // namespace

// The base must move towards the apple. At a yaw of 180 degrees a transposed rotation is the same, so use others too.
TEST(VisualServoTest, BaseMovesTowardsApple) {
  for (double yaw : {0.0, M_PI_2, M_PI, -M_PI_2, 0.6, -2.3}) {
    for (int axis = 0; axis < 3; ++axis) {
      for (double sign : {-1.0, 1.0}) {
        const Eigen::Vector3d start(0.0, 0.0, 1.0);
        VisualServo servo(kParams, start, yaw, 0.0);
        const Eigen::Matrix3d heading = attitude(0.0, 0.0, yaw);
        // Start aligned, 20 cm away. Then the apple moves in map frame.
        const Eigen::Vector3d aligned = kParams.grab_point + Eigen::Vector3d(0.2, 0.0, 0.0);
        servo.update(0.0, observe(0.0, aligned, yaw), kParams.grab_point);
        const Eigen::Vector3d moved = sign * 0.06 * Eigen::Vector3d::Unit(axis);
        const Eigen::Vector3d before = servo.update(0.0, std::nullopt, kParams.grab_point).base_setpoint;
        const ServoCommand after =
            servo.update(0.05, observe(0.05, aligned + heading.transpose() * moved, yaw), kParams.grab_point);
        const Eigen::Vector3d step = after.base_setpoint - before;
        EXPECT_GT(step.normalized().dot(moved.normalized()), 0.99) << "yaw " << yaw << " axis " << axis;
      }
    }
  }
}

// Same as a parked test: the base stays in place 14 cm back, then something pushes it closer to the apple.
TEST(VisualServoTest, MovesBackWhenTooClose) {
  for (double yaw : {0.0, M_PI_2, M_PI, -2.3}) {
    for (double push : {0.05, 0.06, 0.07}) {
      VisualServo servo(kParams, Eigen::Vector3d(0.0, 0.0, 1.0), yaw, 0.0);
      double before = 0.0, after = 0.0;
      for (int i = 0; i <= 56; ++i) {
        const double t = i * kDt;
        const double pushed = std::clamp((t - 0.6) / 0.6, 0.0, 1.0) * push;
        servo.update(t, observe(t, kParams.grab_point + Eigen::Vector3d(0.14 - pushed, 0.0, 0.0), yaw),
                     kParams.grab_point);
        if (i == 32) {
          before = servo.forward_travel();
          // The approach continues before the push, so smaller pushes only bring the base to where it should be.
          ASSERT_GT(servo.standoff() - (0.14 - pushed), kParams.max_approach_ahead_error);
        }
        after = servo.forward_travel();
      }
      printf("yaw %.1f, pushed %.0f cm: setpoint moved %.1f mm forward in 1.2 s\n", yaw, 100 * push,
             1e3 * (after - before));
      EXPECT_LT(after, before);
    }
  }
}

TEST(VisualServoTest, TiltDoesNotMoveBase) {
  for (double yaw : {0.0, M_PI_2, M_PI, -2.3}) {
    VisualServo servo(kParams, Eigen::Vector3d(0.0, 0.0, 1.0), yaw, 0.0);
    const Eigen::Vector3d apple = kParams.grab_point;  // At the grab position, so there is no approach.
    Eigen::Vector3d setpoint = Eigen::Vector3d::Zero();
    for (int i = 0; i < 20; ++i) {
      const Eigen::Matrix3d tilt = attitude(0.0, 0.0, yaw).transpose() * attitude(0.05 * i / 20, -0.1 * i / 20, yaw);
      const AppleObservation o{i * kDt, tilt.transpose() * apple, attitude(0.05 * i / 20, -0.1 * i / 20, yaw)};
      setpoint = servo.update(i * kDt, o, kParams.grab_point).base_setpoint;
    }
    EXPECT_LT((setpoint - Eigen::Vector3d(0.0, 0.0, 1.0)).norm(), 1e-6);
  }
}

TEST(VisualServoTest, ReachesAppleWithDelayAndDrift) {
  double worst_error = 0.0, worst_time = 0.0, worst_closest = 1.0, worst_side = 0.0;
  double worst_closing = 1.0, worst_grab_past = 0.0, worst_grab_side = 0.0, worst_closed = 0.0;
  int runs = 0;
  for (double yaw : {0.0, M_PI_2, M_PI, -2.3}) {
    for (double delay : {0.03, 0.06, 0.15}) {
      for (double response : {0.6, 1.0, 1.6}) {
        for (double drift : {0.0, 0.015}) {
          for (double side : {-0.08, 0.08}) {
            for (double tilt_error : {-0.05, 0.0, 0.05}) {
              Scenario s;
              s.yaw = yaw;
              s.delay = delay;
              s.response = response;
              s.drift = drift;
              s.start_error = Eigen::Vector3d(0.5 * side, side, -0.7 * side);
              s.tilt_error = tilt_error;
              const Result r = simulate(s, ++runs);
              EXPECT_EQ(r.state, ServoState::READY)
                  << "yaw " << yaw << " delay " << delay << " response " << response << " drift " << drift
                  << " side " << side << " tilt error " << tilt_error << " time " << r.time << " error " << r.error;
              EXPECT_LT(r.error, 0.02);
              // There are about 2 cm between a held apple and arm_link_3.
              EXPECT_LT(r.grab_past, 0.02) << "The arm could push the apple";
              // In a parked test, the fingers touched the apple when it was 2.5 cm to the side.
              EXPECT_LT(r.grab_side, 0.025) << "The fingers could push the apple";
              EXPECT_LT(r.closed_error, 0.025) << "The apple moved away while the gripper closed";
              EXPECT_GT(r.closest, -0.03) << "The base went too far forward";
              EXPECT_LT(r.max_side, 0.05) << "The base was not aligned close to the apple";
              worst_error = std::max(worst_error, r.error);
              worst_time = std::max(worst_time, r.time);
              worst_closest = std::min(worst_closest, r.closest);
              worst_closing = std::min(worst_closing, r.closest_closing);
              worst_grab_past = std::max(worst_grab_past, r.grab_past);
              worst_grab_side = std::max(worst_grab_side, r.grab_side);
              worst_closed = std::max(worst_closed, r.closed_error);
              worst_side = std::max(worst_side, r.max_side);
            }
          }
        }
      }
    }
  }
  printf("%d runs: largest true error when ready %.1f cm, slowest %.0f s, furthest past the grab position %.1f cm, "
         "largest sideways error close to it %.1f cm\n",
         runs, 100 * worst_error, worst_time, -100 * worst_closest, 100 * worst_side);
  printf("base past the grab position while closing: %.1f cm, grab point: past the apple %.1f cm, sideways %.1f cm, "
         "error while closing %.1f cm\n",
         -100 * worst_closing, 100 * worst_grab_past, 100 * worst_grab_side, 100 * worst_closed);
}

// Moves about as fast as the drift of PX4's estimate in a real flight, up to 2.4 cm/s rms.
TEST(VisualServoTest, KeepsClearanceWithFastDrift) {
  struct Drift {
    double amplitude, speed;
    bool must_be_ready;
  };
  // With the strongest drift it may never be ready, but it must not push the apple.
  for (const Drift &d : {Drift{0.015, 2.0, true}, Drift{0.025, 2.3, false}}) {
    int runs = 0, ready = 0;
    double worst_past = 0.0, worst_side = 0.0, worst_closed = 0.0;
    for (double yaw : {0.0, M_PI_2}) {
      for (double delay : {0.03, 0.06, 0.15}) {
        for (double response : {0.6, 1.0, 1.6}) {
          for (double side : {-0.08, 0.08}) {
            for (double tilt_error : {-0.05, 0.0, 0.05}) {
              Scenario s;
              s.yaw = yaw;
              s.delay = delay;
              s.response = response;
              s.drift = d.amplitude;
              s.drift_speed = d.speed;
              s.start_error = Eigen::Vector3d(0.5 * side, side, -0.7 * side);
              s.tilt_error = tilt_error;
              const Result r = simulate(s, ++runs);
              EXPECT_LT(r.grab_past, 0.02);
              EXPECT_LT(r.grab_side, 0.025);
              worst_past = std::max(worst_past, r.grab_past);
              worst_side = std::max(worst_side, r.grab_side);
              if (r.state == ServoState::READY) {
                ++ready;
                worst_closed = std::max(worst_closed, r.closed_error);
              }
            }
          }
        }
      }
    }
    printf("drift %.1f cm, speed %.1f: ready in %d of %d runs, grab point past %.1f cm, sideways %.1f cm, while "
           "closing %.1f cm\n",
           100 * d.amplitude, d.speed, ready, runs, 100 * worst_past, 100 * worst_side, 100 * worst_closed);
    if (d.must_be_ready) {
      EXPECT_EQ(ready, runs);
      EXPECT_LT(worst_closed, 0.025);
    }
  }
}

TEST(VisualServoTest, ArmFollowsWhileBaseIsHeld) {
  VisualServo servo(kParams, Eigen::Vector3d(0.0, 0.0, 1.0), 0.0, 0.0);
  const Eigen::Vector3d apple = kParams.grab_point;
  const ServoCommand before = servo.update(0.05, observe(0.05, apple), kParams.grab_point);
  servo.hold_base();
  const ServoCommand after =
      servo.update(0.1, observe(0.1, apple + Eigen::Vector3d(0.0, 0.02, 0.0)), kParams.grab_point);
  EXPECT_EQ(after.base_setpoint, before.base_setpoint);
  EXPECT_NEAR(after.arm_target.y() - before.arm_target.y(), 0.02, 1e-9);
}

TEST(VisualServoTest, StopsWhenAppleIsLostAndStaysLost) {
  VisualServo servo(kParams, Eigen::Vector3d(0.0, 0.0, 1.0), 0.0, 0.0);
  const Eigen::Vector3d apple = kParams.grab_point + Eigen::Vector3d(0.2, 0.01, 0.0);
  double t = 0.0;
  for (; t < 1.0; t += kDt) {
    servo.update(t, observe(t, apple), kParams.grab_point);
  }
  const double last = t - kDt;
  // Old positions still count for a moment, then everything stops.
  for (t = last + kDt; t <= last + 0.3; t += kDt) {
    servo.update(t, std::nullopt, kParams.grab_point);
  }
  const ServoCommand stopped = servo.update(last + 0.35, std::nullopt, kParams.grab_point);
  EXPECT_EQ(stopped.state, ServoState::APPROACHING);
  EXPECT_FALSE(servo.grab_error());
  const ServoCommand later = servo.update(last + 0.7, std::nullopt, kParams.grab_point);
  EXPECT_EQ(later.state, ServoState::APPROACHING);
  EXPECT_EQ(later.base_setpoint, stopped.base_setpoint);
  EXPECT_EQ(later.arm_target, stopped.arm_target);
  EXPECT_EQ(servo.update(last + 0.85, std::nullopt, kParams.grab_point).state, ServoState::LOST);
  const ServoCommand back = servo.update(last + 1.2, observe(last + 1.2, apple), kParams.grab_point);
  EXPECT_EQ(back.state, ServoState::LOST);
  EXPECT_EQ(back.base_setpoint, stopped.base_setpoint);
}

TEST(VisualServoTest, ContinuesAfterShortLoss) {
  VisualServo servo(kParams, Eigen::Vector3d(0.0, 0.0, 1.0), 0.0, 0.0);
  const Eigen::Vector3d apple = kParams.grab_point + Eigen::Vector3d(0.2, 0.0, 0.0);
  servo.update(0.0, observe(0.0, apple), kParams.grab_point);
  servo.update(0.6, std::nullopt, kParams.grab_point);
  EXPECT_EQ(servo.update(0.65, observe(0.62, apple), kParams.grab_point).state, ServoState::APPROACHING);
  EXPECT_TRUE(servo.grab_error());
}

TEST(VisualServoTest, IgnoresOtherApplesAndOldImages) {
  VisualServo servo(kParams, Eigen::Vector3d(0.0, 0.0, 1.0), 0.0, 0.0);
  const Eigen::Vector3d apple = kParams.grab_point + Eigen::Vector3d(0.2, 0.0, 0.0);
  // Too far to the side to start with.
  servo.update(0.0, observe(0.0, apple + Eigen::Vector3d(0.0, 0.2, 0.0)), kParams.grab_point);
  EXPECT_FALSE(servo.grab_error());
  servo.update(0.1, observe(0.1, apple), kParams.grab_point);
  const double error = *servo.grab_error();
  // Another apple 12 cm away, and an image from before the last one.
  servo.update(0.15, observe(0.15, apple + Eigen::Vector3d(0.0, 0.12, 0.0)), kParams.grab_point);
  EXPECT_DOUBLE_EQ(*servo.grab_error(), error);
  servo.update(0.2, observe(0.05, apple + Eigen::Vector3d(0.0, 0.02, 0.0)), kParams.grab_point);
  EXPECT_DOUBLE_EQ(*servo.grab_error(), error);
  // Seeing only the other apple counts as losing the first one.
  ServoCommand command;
  for (double t = 0.2; t < 1.2; t += kDt) {
    command = servo.update(t, observe(t, apple + Eigen::Vector3d(0.0, 0.12, 0.0)), kParams.grab_point);
  }
  EXPECT_EQ(command.state, ServoState::LOST);
}

TEST(VisualServoTest, GivesUpSearching) {
  VisualServo servo(kParams, Eigen::Vector3d(0.0, 0.0, 1.0), 0.0, 10.0);
  EXPECT_EQ(servo.update(14.9, std::nullopt, kParams.grab_point).state, ServoState::SEARCHING);
  EXPECT_EQ(servo.update(15.1, std::nullopt, kParams.grab_point).state, ServoState::LOST);
}

TEST(VisualServoTest, LimitsSetpoint) {
  // The base does not follow its setpoint, so that the error never goes away.
  for (double yaw : {0.0, M_PI_2, -2.3}) {
    const Eigen::Vector3d start(0.0, 0.0, 0.4);
    VisualServo servo(kParams, start, yaw, 0.0);
    const Eigen::Vector3d apple = kParams.grab_point + Eigen::Vector3d(0.0, 0.06, -0.06);
    ServoCommand command;
    Eigen::Vector3d previous = start;
    for (double t = 0.0; t < 60.0; t += kDt) {
      command = servo.update(t, observe(t, apple, yaw), kParams.grab_point);
      EXPECT_LE((command.base_setpoint - previous).norm(),
                (kParams.max_base_speed + kParams.approach_speed + kParams.max_proportional_speed) * kDt + 1e-9);
      EXPECT_LE((command.arm_target - kParams.grab_point).norm(), kParams.max_arm_correction + 1e-9);
      EXPECT_LE(command.arm_target.x() - kParams.grab_point.x(), kParams.max_arm_forward_correction + 1e-9);
      previous = command.base_setpoint;
    }
    EXPECT_NEAR(command.base_setpoint.z(), kParams.min_height, 1e-9);
    EXPECT_LE((command.base_setpoint - start).head<2>().norm(), kParams.max_side_travel + 1e-9);
  }
}

TEST(VisualServoTest, FreezeStopsCorrections) {
  VisualServo servo(kParams, Eigen::Vector3d(0.0, 0.0, 1.0), 0.0, 0.0);
  const Eigen::Vector3d apple = kParams.grab_point + Eigen::Vector3d(0.0, 0.01, 0.0);
  const ServoCommand before = servo.update(0.05, observe(0.05, apple), kParams.grab_point);
  servo.freeze();
  const ServoCommand after =
      servo.update(0.1, observe(0.1, apple + Eigen::Vector3d(0.0, 0.02, 0.0)), kParams.grab_point);
  EXPECT_EQ(after.base_setpoint, before.base_setpoint);
  EXPECT_EQ(after.arm_target, before.arm_target);
  EXPECT_EQ(servo.update(5.0, std::nullopt, kParams.grab_point).state, before.state);
}

TEST(VisualServoTest, IsOnlyReadyWhenCloseAndStill) {
  VisualServo servo(kParams, Eigen::Vector3d(0.0, 0.0, 1.0), 0.0, 0.0);
  // Moves past the grab point at 5 cm/s, with the arm following it.
  for (int i = 0; i < 40; ++i) {
    const Eigen::Vector3d apple = kParams.grab_point + Eigen::Vector3d(0.0, 0.05 * kDt * i, 0.0);
    EXPECT_NE(servo.update(i * kDt, observe(i * kDt, apple), apple).state, ServoState::READY);
  }
}

TEST(ArmServoTest, NominalPoseMatchesGrabPoint) {
  ArmServo arm = make_arm();
  EXPECT_LT((base_T_arm() * arm.grab_point(kNominal) - kParams.grab_point).norm(), 1e-3);
}

TEST(ArmServoTest, ReachesTargetsAroundNominalPose) {
  double worst = 0.0;
  int reached = 0, total = 0;
  for (int i = 0; i <= 6; ++i) {
    for (int j = 0; j < 12; ++j) {
      const double theta = M_PI * i / 6, phi = 2 * M_PI * j / 12;
      const Eigen::Vector3d offset = kParams.max_arm_correction * Eigen::Vector3d(std::sin(theta) * std::cos(phi),
                                                                                 std::sin(theta) * std::sin(phi),
                                                                                 std::cos(theta));
      // VisualServo does not ask for more than this.
      Eigen::Vector3d in_base = base_T_arm().linear() * offset;
      in_base.x() = std::min(in_base.x(), kParams.max_arm_forward_correction);
      ArmServo arm = make_arm();
      const Eigen::Vector3d target = arm.grab_point(kNominal) + base_T_arm().linear().transpose() * in_base;
      Eigen::VectorXd joints = kNominal;
      for (int k = 0; k < 100; ++k) {
        const Eigen::VectorXd next = arm.step(target, kDt);
        EXPECT_LE((next - joints).cwiseAbs().maxCoeff(), 0.4 * kDt + 1e-9);
        joints = next;
      }
      EXPECT_LE((joints - kNominal).cwiseAbs().maxCoeff(), 0.6 + 1e-9);
      const double error = (target - arm.grab_point(joints)).norm();
      worst = std::max(worst, error);
      reached += error < 0.003;
      ++total;
    }
  }
  printf("%d of %d targets reached within 3 mm, largest error %.1f mm\n", reached, total, 1e3 * worst);
  EXPECT_EQ(reached, total);
}

int main(int argc, char **argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
