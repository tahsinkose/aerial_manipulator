#pragma once

#include <gazebo/physics/physics.hh>
#include <ros/ros.h>

namespace gazebo {

class FakeGraspingGripper {
public:
  FakeGraspingGripper();
  FakeGraspingGripper(
      physics::ModelPtr &_model, const std::string &_gripperName,
      std::vector<std::string> &_fingerCollisionNames,
      bool _disableCollisionsWhenAttached, double _releaseTolerance,
      double _forcesAngleTolerance, double _minForceRatio,
      int _gripCountThreshold, double _minGripDuration,
      ros::Publisher _grasping_publisher, physics::JointPtr _fixedJoint,
      physics::LinkPtr _palmLink, const physics::Joint_V &_fingerJoints)
      : model(_model), gripperName(_gripperName),
        fingerCollisionNames(_fingerCollisionNames),
        fingerJoints(_fingerJoints), fixedJoint(_fixedJoint),
        palmLink(_palmLink),
        disableCollisionsOnAttach(_disableCollisionsWhenAttached),
        releaseTolerance(_releaseTolerance),
        forcesAngleTolerance(_forcesAngleTolerance),
        minForceRatio(_minForceRatio), gripCountThreshold(_gripCountThreshold),
        minGripDuration(_minGripDuration),
        fakeGraspingPublisher(_grasping_publisher) {}

  FakeGraspingGripper(const FakeGraspingGripper &fg)
      : model(fg.model), gripperName(fg.gripperName),
        fingerCollisionNames(fg.fingerCollisionNames),
        fingerJoints(fg.fingerJoints), fixedJoint(fg.fixedJoint),
        palmLink(fg.palmLink),
        disableCollisionsOnAttach(fg.disableCollisionsOnAttach),
        releaseTolerance(fg.releaseTolerance),
        forcesAngleTolerance(fg.forcesAngleTolerance),
        minForceRatio(fg.minForceRatio),
        gripCountThreshold(fg.gripCountThreshold),
        minGripDuration(fg.minGripDuration),
        fakeGraspingPublisher(fg.fakeGraspingPublisher) {}

  virtual ~FakeGraspingGripper();

  // Check time diference between collisions to check if gripping.
  void updateGripper();

  // Returns the name of the gripper
  std::string getGripperName();

  // Returns true if the string provided is the link grasped.
  bool isGraspedObject(const std::string &linkName);

  // Returns the grasped object name.
  std::string graspedObject();

  // Processes and stores collisions with the fingers.
  void processCollision(const physics::Contact &contact,
                        const physics::CollisionPtr &collision1,
                        const physics::CollisionPtr &collision2);

  class CollisionInfo {
  public:
    CollisionInfo() : sum(0) {}
    CollisionInfo(const CollisionInfo &originalCollisionInfo)
        : collidingLink(originalCollisionInfo.collidingLink),
          collidingObject(originalCollisionInfo.collidingObject),
          force(originalCollisionInfo.force),
          position(originalCollisionInfo.position),
          objectPosition(originalCollisionInfo.objectPosition),
          sum(originalCollisionInfo.sum) {}

    // Collision pointer for storing the collision link and object
    physics::CollisionPtr collidingLink, collidingObject;

    // Average force vector of the collision
    ignition::math::Vector3d force;

    // Contact position
    ignition::math::Vector3d position;

    // Object position
    ignition::math::Vector3d objectPosition;

    // Average of force and positoin
    int sum;
  };
  class GripperObjectForceCounter {
  public:
    // Forces affecting the objects
    std::vector<ignition::math::Vector3d> appliedForces;

    // Gripper force count.
    int gripperCounter;

    // maximum number of contacts of the gripper.
    int maxGripperContactCnt;
  };

private:
  // Attaches the object if it has been gripped for long enough while closing.
  void handleAttachment(const std::string &objName,
                        const GripperObjectForceCounter &objContInfo);

  // Releases the object if it slipped from the palm or the gripper opened.
  void handleDetachment();

  // Returns how far the fingers are open: the sum of absolute joint angles.
  double aperture() const;

  // Updates whether the gripper is closing, from the measured finger joints.
  void updateClosing();

  // Returns true if the object has been gripped long enough to attach it.
  bool gripSustained(const std::string &objName);

  // Creates a joint between the grasped object and configured palm.
  bool graspObject(const std::string &attachedLinkName);

  // Removes the joint between the grasped object and palm.
  bool releaseObject(const std::string &objName);

  // Publishes a grasping event to the grasping topic.
  void publishGraspingEvent(const std::string &graspingGripperName,
                            const std::string &objName, int event);

  /* Checks if an object is considered gripped based on min angle difference and
   * min length ratio. This function is the core part of the plug-in. All
   * contact forces between the left/right gripper and all object are collected.
   * Then all contact forces between an object and a gripper are checked
   * pairwise. The function returns true if at least one pair fulfills the
   * "gripped" criteria. The criteria is fulfilled and the object is considered
   * "gripped" if two contact forces form a minimum angle greater then
   * minAngleDiff and if their norms minimum ratio is at least lengthRatio.
   * checkGrip is executed on every update iteration (OnUpdate). Each time
   * checkGrip returns true while the gripper is closing, the object's grip
   * candidate is updated. Once it has enough updates (gripCountThreshold) over
   * enough time (minGripDuration), the object is attached to the gripper. */
  bool checkGrip(const std::vector<ignition::math::Vector3d> &forces,
                 float minAngleDiff, float lengthRatio);

  // Pointer to the parent model
  physics::ModelPtr model;

  // Name of the gripper.
  std::string gripperName;

  // Names of the gripper links.
  std::vector<std::string> fingerNames;

  // Names of the gripper links collisions.
  std::vector<std::string> fingerCollisionNames;

  // Joints that open and close the fingers. Zero is fully closed.
  physics::Joint_V fingerJoints;

  // Joint pointer for the fake grasping joint.
  physics::JointPtr fixedJoint;

  // Palm link which the joint will attach to.
  physics::LinkPtr palmLink;

  // If enabled disables collision with the object.
  bool disableCollisionsOnAttach;

  // The tolerance for vector difference to consider it no longer touching.
  double releaseTolerance;

  /* An Object is considered "gripped" if at least two opposing forces exist
   * which form a minimum angle of forcesAngleTolerance */
  double forcesAngleTolerance;

  /* An Object is considered "gripped" if at least two opposing forces exist
   * which norms have at least a ratio of minForceRatio. */
  double minForceRatio;

  // Grasped link.
  std::string attachedLink;

  // Colliding points mapped by gripper and object.
  std::map<std::string, std::map<std::string, CollisionInfo>> contacts;

  // An object that is being gripped, but isn't attached yet.
  struct GripCandidate {
    int updates = 0;
    common::Time first, last;
  };
  std::map<std::string, GripCandidate> gripCandidates;

  // Pose of the object relative to the palm, and finger aperture, at attach.
  ignition::math::Pose3d attachPose;
  double attachAperture = 0.0;

  // Closing state: the widest aperture since the last close, and the narrowest
  // one and the time it was reached during this close.
  bool apertureInitialized = false;
  bool closing = false;
  double maxAperture = 0.0;
  double minAperture = 0.0;
  common::Time lastClosingProgress;

  // mutex protects contacts
  std::mutex mutexContacts;

  // Number of updates with a grip needed to attach the object.
  int gripCountThreshold;

  // How long [s, simulation time] the grip must last to attach the object.
  // Updates aren't evenly spaced, so counting them isn't enough.
  double minGripDuration;

  ros::Publisher fakeGraspingPublisher;
};
} // namespace gazebo
