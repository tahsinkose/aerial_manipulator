#!/usr/bin/env python3
"""Tracks one apple with the drone's RGB-D camera, and maps the apples it sees.

Run this in the namespace of a drone. It publishes the centre of the apple on
apple_tracker/position (geometry_msgs/PointStamped), in the optical frame of
the camera and with the stamp of the image. Positions relative to the camera
don't depend on PX4's position estimate.

It only publishes when it sees the apple, so users must treat an old stamp as a
lost apple. It keeps following the same apple, and only picks another one after
it hasn't seen it for lost_timeout seconds.

It starts with the apple closest to the camera. A point on apple_tracker/target
(geometry_msgs/PointStamped) makes it start with the apple nearest that point
instead, if one is within max_start_distance of it, and with none otherwise.
That picks the right apple out of a bunch. It applies to the next apple it
starts with, so it also drops the apple it follows.

Every apple it sees up to map_max_distance away is also added to a map in
map_frame (earth by default). Sightings of the same apple are averaged, and
apples seen in at least min_sightings images are published on
apple_tracker/apples (geometry_msgs/PoseArray, latched) after each image
that adds to the map. They are also published as spheres, with the radius
estimated from their outline, on apple_tracker/apple_map
(quad_manipulator_msgs/AppleArray, latched). The service
apple_tracker/clear_map (std_srvs/Empty) empties the map.
"""
import copy

import cv2
import message_filters
import numpy as np
import rospy
import tf2_geometry_msgs  # noqa: F401, registers PointStamped with tf2.
import tf2_ros
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose, PoseArray, PointStamped
from quad_manipulator_msgs.msg import Apple, AppleArray
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Empty, EmptyResponse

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
# Share of an apple's pixels that lie inside its outline, for estimating the
# radius robustly to stray pixels.
OUTLINE_PERCENTILE = 98
# Pixels of an apple's outline that the depth edges and the colour boundary
# strip off its pixels, which are grown back by this much within the colour
# mask to find its outline. Only pixels that the depth image puts within
# OUTLINE_REACH times the expected radius of the centre are taken, so that a
# background of a similar colour, such as soil, is left out.
OUTLINE_GROWTH = 3
OUTLINE_REACH = 2.0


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


def outline_radius(u, v, centre, fx, fy, cx, cy):
    """Estimates the radius of a sphere from the pixels (u, v) inside its
    outline and its centre in the optical frame.

    The camera, at the origin, sees the outline at the angle asin(radius /
    distance) from the line of sight through the centre. That angle doesn't
    depend on the depth of the pixels, which is unreliable at the outline.
    """
    rays = np.column_stack(((u - cx) / fx, (v - cy) / fy, np.ones(len(u))))
    rays /= np.linalg.norm(rays, axis=1)[:, None]
    distance = np.linalg.norm(centre)
    cosines = np.clip(rays @ (centre / distance), -1.0, 1.0)
    angle = np.percentile(np.arccos(cosines), OUTLINE_PERCENTILE)
    return float(distance * np.sin(angle))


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
        return [centre for centre, _ in self.detect_spheres(
            rgb, depth, fx, fy, cx, cy)]

    def detect_spheres(self, rgb, depth, fx, fy, cx, cy):
        """Returns the centre, in the optical frame, and the estimated radius
        of each apple. The centre is fitted with the expected radius."""
        valid = np.isfinite(depth) & (depth > 0) & (depth < self.max_distance)
        # Separate the apple from objects behind or in front of it.
        filled = np.where(valid, depth, 10.0 * self.max_distance).astype(
            np.float32)
        kernel = np.ones((3, 3), np.uint8)
        edges = cv2.dilate(filled, kernel) - cv2.erode(filled, kernel)
        colour = self.mask(rgb) > 0
        mask = (colour & valid & (edges < DEPTH_EDGE)).astype(np.uint8)
        count, labels, stats, _ = cv2.connectedComponentsWithStats(
            mask, connectivity=4)
        centres = []
        for label in range(1, count):
            if stats[label, cv2.CC_STAT_AREA] < MIN_FIT_POINTS:
                continue
            blob = (labels == label).astype(np.uint8)
            v, u = np.nonzero(blob)
            z = depth[v, u].astype(float)
            points = np.column_stack(
                ((u - cx) * z / fx, (v - cy) * z / fy, z))
            centre = fit_sphere(points, self.radius)
            if centre is not None:
                left, top, width, height = stats[label, :4]
                g = OUTLINE_GROWTH
                window = (slice(max(top - g, 0), top + height + g),
                          slice(max(left - g, 0), left + width + g))
                grown = cv2.dilate(blob[window], kernel, iterations=g) & \
                    colour[window]
                gv, gu = np.nonzero(grown)
                gv, gu = gv + window[0].start, gu + window[1].start
                gz = depth[gv, gu].astype(float)
                near = np.linalg.norm(np.column_stack(
                    ((gu - cx) * gz / fx, (gv - cy) * gz / fy, gz)) - centre,
                    axis=1) <= OUTLINE_REACH * self.radius
                centres.append((centre, outline_radius(
                    gu[near], gv[near], centre, fx, fy, cx, cy)))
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


class AppleMap:
    """Averages sightings of apples, in a fixed frame, into one entry each."""

    def __init__(self, merge_distance=0.05):
        self.merge_distance = merge_distance
        self.sums = []
        self.counts = []
        self.radii = []

    def add(self, position, radius=None):
        """Adds a sighting, with the radius estimated in it if any, to the
        nearest apple within merge_distance, or as a new apple."""
        position = np.asarray(position, dtype=float)
        if self.counts:
            means = self.positions()
            distances = np.linalg.norm(means - position, axis=1)
            nearest = int(np.argmin(distances))
            if distances[nearest] <= self.merge_distance:
                self.sums[nearest] = self.sums[nearest] + position
                self.counts[nearest] += 1
                if radius is not None:
                    self.radii[nearest].append(radius)
                return
        self.sums.append(position)
        self.counts.append(1)
        self.radii.append([] if radius is None else [radius])

    def positions(self, min_sightings=1):
        """Returns the averaged positions of the apples seen often enough."""
        return np.array([total / count
                         for total, count in zip(self.sums, self.counts)
                         if count >= min_sightings]).reshape(-1, 3)

    def spheres(self, min_sightings=1):
        """Returns the averaged position, the median of the estimated radii
        (NaN if none) and the number of sightings of each apple seen often
        enough."""
        return [(total / count,
                 float(np.median(radii)) if radii else float('nan'), count)
                for total, count, radii in zip(self.sums, self.counts,
                                               self.radii)
                if count >= min_sightings]

    def clear(self):
        self.sums = []
        self.counts = []
        self.radii = []


class AppleTrackerNode:
    def __init__(self):
        self.bridge = CvBridge()
        self.max_distance = rospy.get_param('~max_distance', 1.0)
        self.map_max_distance = rospy.get_param('~map_max_distance', 1.5)
        self.detector = AppleDetector(
            radius=rospy.get_param('~apple_radius', 0.03),
            max_distance=max(self.max_distance, self.map_max_distance))
        self.tracker = AppleTracker(
            max_jump=rospy.get_param('~max_jump', 0.05),
            lost_timeout=rospy.get_param('~lost_timeout', 1.0))
        self.max_start_distance = rospy.get_param('~max_start_distance', 0.1)
        self.map_frame = rospy.get_param('~map_frame', 'earth')
        self.min_sightings = rospy.get_param('~min_sightings', 5)
        self.map = AppleMap(rospy.get_param('~merge_distance', 0.05))
        self.target = None
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.apples_pub = rospy.Publisher(
            'apple_tracker/apples', PoseArray, queue_size=1, latch=True)
        self.apple_map_pub = rospy.Publisher(
            'apple_tracker/apple_map', AppleArray, queue_size=1, latch=True)
        rospy.Subscriber('apple_tracker/target', PointStamped,
                         self.handle_target, queue_size=1)
        rospy.Service('apple_tracker/clear_map', Empty, self.handle_clear)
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

    def handle_target(self, msg):
        self.target = msg
        self.tracker.position = None
        self.tracker.stamp = None

    def handle_clear(self, _):
        self.map.clear()
        self.publish_map()
        return EmptyResponse()

    def transform(self, point, frame):
        """Returns point (PointStamped) in frame as an array, or None."""
        try:
            point = self.tf_buffer.transform(
                point, frame, rospy.Duration(0.1)).point
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException) as error:
            rospy.logwarn_throttle(
                5.0, 'Cannot transform from %s to %s: %s',
                point.header.frame_id, frame, error)
            return None
        return np.array([point.x, point.y, point.z])

    def publish_map(self):
        msg = PoseArray()
        msg.header.stamp = rospy.Time.now()
        msg.header.frame_id = self.map_frame
        spheres = AppleArray(header=msg.header)
        for position, radius, sightings in self.map.spheres(
                self.min_sightings):
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = position
            pose.orientation.w = 1.0
            msg.poses.append(pose)
            spheres.apples.append(
                Apple(pose=pose, radius=radius, sightings=sightings))
        self.apples_pub.publish(msg)
        self.apple_map_pub.publish(spheres)

    def add_to_map(self, spheres, header):
        """Adds the spheres (centre in the optical frame, radius) to the
        map."""
        point = PointStamped()
        point.header = header
        added = False
        for centre, radius in spheres:
            if np.linalg.norm(centre) > self.map_max_distance:
                continue
            point.point.x, point.point.y, point.point.z = centre
            position = self.transform(point, self.map_frame)
            if position is None:
                return
            self.map.add(position, radius)
            added = True
        if added:
            self.publish_map()

    def handle_images(self, rgb_msg, depth_msg, info):
        rgb = self.bridge.imgmsg_to_cv2(rgb_msg, desired_encoding='rgb8')
        depth = self.bridge.imgmsg_to_cv2(depth_msg, desired_encoding='32FC1')
        spheres = self.detector.detect_spheres(
            rgb, depth, info.K[0], info.K[4], info.K[2], info.K[5])
        self.add_to_map(spheres, rgb_msg.header)
        centres = [c for c, _ in spheres
                   if np.linalg.norm(c) <= self.max_distance]
        expected = None
        target = self.target
        # Look the target up even while following an apple, since the tracker
        # starts again with the apple nearest it once it loses that apple.
        if target is not None:
            # The target stays where it is in its frame, so look it up in the
            # camera's frame at the time of the image.
            target = PointStamped(header=copy.copy(target.header),
                                  point=target.point)
            target.header.stamp = rgb_msg.header.stamp
            expected = self.transform(target, rgb_msg.header.frame_id)
            if expected is None:
                return
        position = self.tracker.update(
            centres, rgb_msg.header.stamp.to_sec(), expected,
            self.max_start_distance)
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
