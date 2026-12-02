#!/usr/bin/env python3
"""Tracks one apple with the drone's RGB-D camera.

Run this in the namespace of a drone. It publishes the centre of the apple on
apple_tracker/position (geometry_msgs/PointStamped), in the optical frame of
the camera and with the stamp of the image. Positions relative to the camera
don't depend on PX4's position estimate.

It only publishes when it sees the apple, so users must treat an old stamp as a
lost apple. It keeps following the same apple, and only picks another one after
it hasn't seen it for lost_timeout seconds.

It starts with the apple closest to the camera. If the private parameters
expected_x, expected_y and expected_z give where the apple to follow is, in
expected_frame (earth by default), it starts with the apple nearest that
position instead, if one is within max_start_distance of it. That picks the
right apple out of a bunch.
"""
import cv2
import message_filters
import numpy as np
import rospy
import tf2_geometry_msgs  # noqa: F401, registers PointStamped with tf2.
import tf2_ros
from cv_bridge import CvBridge
from geometry_msgs.msg import PointStamped
from sensor_msgs.msg import CameraInfo, Image

MAX_FIT_POINTS = 600
MIN_FIT_POINTS = 60
MIN_INLIER_RATIO = 0.6
INLIER_DISTANCE = 0.006  # m
FIT_ITERATIONS = 15
# A sphere must fit this much better than a plane. Otherwise, flat patches of
# ground pass as apples.
MAX_SPHERE_TO_PLANE_ERROR = 0.35
# Depth change between neighbouring pixels that separates objects.
DEPTH_EDGE = 0.01  # m


def fit_sphere(points, radius):
    """Fits a sphere of known radius to points on its visible side.

    Returns its centre, or None if the points don't look like that sphere.
    """
    if len(points) < MIN_FIT_POINTS:
        return None
    if len(points) > MAX_FIT_POINTS:
        points = points[np.linspace(
            0, len(points) - 1, MAX_FIT_POINTS).astype(int)]
    middle = np.median(points, axis=0)
    # The camera is at the origin and sees the near side.
    centre = middle * (1.0 + 0.7 * radius / np.linalg.norm(middle))
    inliers = np.ones(len(points), dtype=bool)
    for i in range(FIT_ITERATIONS):
        offsets = centre - points[inliers]
        distances = np.maximum(np.linalg.norm(offsets, axis=1), 1e-6)
        jacobian = offsets / distances[:, None]
        step = np.linalg.lstsq(jacobian, radius - distances, rcond=None)[0]
        centre = centre + step
        # Let the centre settle before dropping points.
        if i >= 3:
            errors = np.abs(np.linalg.norm(centre - points, axis=1) - radius)
            inliers = errors < INLIER_DISTANCE
            if inliers.sum() < max(MIN_FIT_POINTS,
                                   MIN_INLIER_RATIO * len(points)):
                return None
        if i > 3 and np.linalg.norm(step) < 1e-5:
            break
    surface = points[inliers]
    sphere_error = np.sqrt(np.mean(
        (np.linalg.norm(centre - surface, axis=1) - radius)**2))
    # The smallest singular value gives the error of the best plane.
    plane_error = np.linalg.svd(
        surface - surface.mean(axis=0), compute_uv=False)[-1] / \
        np.sqrt(len(surface))
    if sphere_error > MAX_SPHERE_TO_PLANE_ERROR * plane_error:
        return None
    # The centre must be behind the surface that the camera sees.
    if not np.isfinite(centre).all() or \
            np.linalg.norm(centre) <= np.linalg.norm(middle):
        return None
    return centre


class AppleDetector:
    """Finds apples in an image pair. It has no ROS dependencies."""

    def __init__(self, radius=0.03, max_distance=1.0):
        self.radius = radius
        self.max_distance = max_distance

    def mask(self, rgb):
        """Selects the red to yellow colours of the apples.

        The gripper has a similar hue, but its saturation is higher.
        """
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        # Red is at both ends of the hue range, which is 0-179 in OpenCV.
        return cv2.inRange(hsv, (0, 100, 30), (30, 215, 255)) | \
            cv2.inRange(hsv, (170, 100, 30), (179, 215, 255))

    def detect(self, rgb, depth, fx, fy, cx, cy):
        """Returns the centres of the apples in the optical frame."""
        valid = np.isfinite(depth) & (depth > 0) & (depth < self.max_distance)
        # Separate the apple from objects behind or in front of it.
        filled = np.where(valid, depth, 10.0 * self.max_distance).astype(
            np.float32)
        kernel = np.ones((3, 3), np.uint8)
        edges = cv2.dilate(filled, kernel) - cv2.erode(filled, kernel)
        mask = ((self.mask(rgb) > 0) & valid & (edges < DEPTH_EDGE)).astype(
            np.uint8)
        count, labels, stats, _ = cv2.connectedComponentsWithStats(
            mask, connectivity=4)
        centres = []
        for label in range(1, count):
            if stats[label, cv2.CC_STAT_AREA] < MIN_FIT_POINTS:
                continue
            v, u = np.nonzero(labels == label)
            z = depth[v, u].astype(float)
            points = np.column_stack(
                ((u - cx) * z / fx, (v - cy) * z / fy, z))
            centre = fit_sphere(points, self.radius)
            if centre is not None:
                centres.append(centre)
        return centres


class AppleTracker:
    """Follows one of the detected apples."""

    def __init__(self, max_jump=0.05, lost_timeout=1.0):
        self.max_jump = max_jump
        self.lost_timeout = lost_timeout
        self.position = None
        self.stamp = None

    def update(self, centres, stamp, expected=None, max_start_distance=0.1):
        """Returns the position of the followed apple, or None if not seen.

        If expected is given, it starts with the apple nearest it, if one is
        within max_start_distance, and with none otherwise.
        """
        if self.stamp is not None and \
                not 0.0 <= stamp - self.stamp <= self.lost_timeout:
            self.position = None
            self.stamp = None
        if not centres:
            return None
        if self.position is None and expected is not None:
            best = min(centres, key=lambda c: np.linalg.norm(c - expected))
            if np.linalg.norm(best - expected) > max_start_distance:
                return None
        elif self.position is None:
            # Start with the closest apple.
            best = min(centres, key=np.linalg.norm)
        else:
            best = min(centres,
                       key=lambda c: np.linalg.norm(c - self.position))
            if np.linalg.norm(best - self.position) > self.max_jump:
                return None
        self.position = best
        self.stamp = stamp
        return best


class AppleTrackerNode:
    def __init__(self):
        self.bridge = CvBridge()
        self.detector = AppleDetector(
            radius=rospy.get_param('~apple_radius', 0.03),
            max_distance=rospy.get_param('~max_distance', 1.0))
        self.tracker = AppleTracker(
            max_jump=rospy.get_param('~max_jump', 0.05),
            lost_timeout=rospy.get_param('~lost_timeout', 1.0))
        self.expected = None
        if rospy.has_param('~expected_x'):
            self.expected = PointStamped()
            self.expected.header.frame_id = rospy.get_param(
                '~expected_frame', 'earth')
            self.expected.point.x = rospy.get_param('~expected_x')
            self.expected.point.y = rospy.get_param('~expected_y')
            self.expected.point.z = rospy.get_param('~expected_z')
            self.max_start_distance = rospy.get_param(
                '~max_start_distance', 0.1)
            self.tf_buffer = tf2_ros.Buffer()
            self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.pub = rospy.Publisher(
            'apple_tracker/position', PointStamped, queue_size=1)
        subs = [
            message_filters.Subscriber(
                'rgbd_camera/color/image_raw', Image, queue_size=2,
                buff_size=2**24),
            message_filters.Subscriber(
                'rgbd_camera/depth/image_raw', Image, queue_size=2,
                buff_size=2**24),
            message_filters.Subscriber(
                'rgbd_camera/color/camera_info', CameraInfo, queue_size=2)]
        self.sync = message_filters.ApproximateTimeSynchronizer(
            subs, queue_size=5, slop=0.01)
        self.sync.registerCallback(self.handle_images)

    def handle_images(self, rgb_msg, depth_msg, info):
        rgb = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='rgb8')
        depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='32FC1')
        centres = self.detector.detect(
            rgb, depth, info.K[0], info.K[4], info.K[2], info.K[5])
        expected = None
        if self.expected is not None and self.tracker.position is None:
            try:
                point = self.tf_buffer.transform(
                    self.expected, rgb_msg.header.frame_id,
                    rospy.Duration(0.1)).point
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                    tf2_ros.ExtrapolationException) as error:
                rospy.logwarn_throttle(
                    5.0, 'No expected apple position yet: %s', error)
                return
            expected = np.array([point.x, point.y, point.z])
        position = self.tracker.update(
            centres, rgb_msg.header.stamp.to_sec(), expected,
            getattr(self, 'max_start_distance', 0.1))
        if position is None:
            return
        msg = PointStamped()
        msg.header = rgb_msg.header
        msg.point.x, msg.point.y, msg.point.z = position
        self.pub.publish(msg)


if __name__ == '__main__':
    rospy.init_node('apple_tracker')
    node = AppleTrackerNode()
    rospy.spin()
