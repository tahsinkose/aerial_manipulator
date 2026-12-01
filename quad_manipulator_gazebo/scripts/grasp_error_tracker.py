#!/usr/bin/env python3
"""Tracks the ground-truth position error between the manipulator's grab point and an apple.

The grab point is where the centre of a held apple is, about 3.2 cm in front of the tooltip. The tooltip itself cannot
reach the centre, since the arm would touch the apple first.

The error is (apple centre - grab point) in Gazebo's world axes, in meters. It only uses Gazebo poses, so it is not
affected by errors in PX4's position estimate.

Published topics:
  grasp_error (geometry_msgs/Vector3Stamped): Error vector.
  grasp_error/distance (std_msgs/Float64): Length of the error vector.
"""

import xml.etree.ElementTree as ET

import numpy as np
import rospy
from gazebo_msgs.srv import GetLinkState
from geometry_msgs.msg import Vector3Stamped
from std_msgs.msg import Float64
from tf.transformations import quaternion_matrix


def get_tooltip_offset(urdf, tip_link):
    """Returns the parent link of the tip and the tip's position in it.

    Gazebo merges the tip into its parent, since they are connected with a fixed joint.
    """
    for joint in ET.fromstring(urdf).findall("joint"):
        child = joint.find("child")
        if child is not None and child.get("link") == tip_link:
            if joint.get("type") != "fixed":
                raise ValueError("%s is not connected with a fixed joint" % tip_link)
            origin = joint.find("origin")
            xyz = origin.get("xyz", "0 0 0") if origin is not None else "0 0 0"
            return joint.find("parent").get("link"), np.array([float(v) for v in xyz.split()])
    raise ValueError("Could not find the joint of %s in robot_description" % tip_link)


class GraspErrorTracker:
    def __init__(self):
        robot = rospy.get_param("~robot_model", rospy.get_namespace().strip("/"))
        self.apple_link = rospy.get_param("~apple_link", "apple_tree::apple::link")
        # The apple's mesh is not centred on its link. This is the centre of the scaled mesh's bounding box.
        self.apple_offset = np.array(rospy.get_param("~apple_center_offset", [-0.0006, -0.0076, 0.0302]))
        self.log_distance = rospy.get_param("~log_distance", 0.5)
        self.rate = rospy.get_param("~rate", 10.0)
        parent, self.tip_offset = get_tooltip_offset(
            rospy.get_param("robot_description"), rospy.get_param("~tip_link", "arm_eef"))
        # From the tooltip to the grab point, in the axes of the tooltip's parent link.
        self.tip_offset = self.tip_offset + np.array(rospy.get_param("~grab_point_offset", [-0.032, 0.0, 0.0]))
        self.tip_parent_link = "%s::%s" % (robot, parent)
        self.closest = float("inf")

        self.error_pub = rospy.Publisher("grasp_error", Vector3Stamped, queue_size=10)
        self.distance_pub = rospy.Publisher("grasp_error/distance", Float64, queue_size=10)
        rospy.wait_for_service("/gazebo/get_link_state")
        self.get_link_state = rospy.ServiceProxy("/gazebo/get_link_state", GetLinkState)

    def get_point(self, link, offset):
        """Returns the world position of a point that is fixed at offset in link, None if link is not available."""
        response = self.get_link_state(link, "world")
        if not response.success:
            rospy.logwarn_throttle(10, "Grasp error: no link named %s in Gazebo yet" % link)
            return None
        p, q = response.link_state.pose.position, response.link_state.pose.orientation
        return np.array([p.x, p.y, p.z]) + quaternion_matrix([q.x, q.y, q.z, q.w])[:3, :3].dot(offset)

    def update(self):
        grab_point = self.get_point(self.tip_parent_link, self.tip_offset)
        apple = self.get_point(self.apple_link, self.apple_offset)
        if grab_point is None or apple is None:
            return
        error = apple - grab_point
        distance = float(np.linalg.norm(error))

        msg = Vector3Stamped()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = "earth"
        msg.vector.x, msg.vector.y, msg.vector.z = error
        self.error_pub.publish(msg)
        self.distance_pub.publish(distance)

        if distance < self.log_distance:
            self.closest = min(self.closest, distance)
            rospy.loginfo_throttle(1.0, "Grasp error: %.1f cm (x %+.1f, y %+.1f, z %+.1f), closest %.1f cm" % (
                (100 * distance,) + tuple(100 * error) + (100 * self.closest,)))

    def run(self):
        rate = rospy.Rate(self.rate)
        while not rospy.is_shutdown():
            try:
                self.update()
                rate.sleep()
            except rospy.ServiceException as e:
                rospy.logwarn_throttle(10, "Grasp error: could not read from Gazebo: %s" % e)
                rospy.rostime.wallsleep(0.5)
            except rospy.ROSInterruptException:
                break


if __name__ == "__main__":
    rospy.init_node("grasp_error_tracker")
    GraspErrorTracker().run()
