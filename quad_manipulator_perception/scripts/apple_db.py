#!/usr/bin/env python3
"""Collects the apples that a team of drones maps into one YAML file.

Each drone's apple_tracker publishes all the apples it has mapped on
<robot>/apple_tracker/apple_map (quad_manipulator_msgs/AppleArray). This node
keeps the latest map of each drone, merges apples that several drones saw, and
writes the result to the YAML file given by the private parameter file, after
each update and at most every write_period seconds. The file is replaced
atomically, so readers never see half of it.

Each apple is stored as a transform from the map frame to the apple, with
identity rotation since an apple is modelled as a sphere, and its shape:

  frame: earth
  apples:
  - id: 0
    transform:
      translation: {x: 11.52, y: -2.13, z: 0.87}
      rotation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
    shape: {type: sphere, radius: 0.031}
    sightings: 57
    seen_by: [uav1, uav3]

Private parameters: robots (list of namespaces), file, merge_distance (apples
closer than this are one apple, default 0.05 m), write_period (default 1 s) and
keep_existing (default false: start empty; true: keep the apples already in the
file and merge the new ones into them).

Each time it writes the file, it also publishes the apples as spheres on
apple_db/apples (visualization_msgs/MarkerArray, latched) for rviz.
"""
import os
import tempfile
import threading

import numpy as np
import yaml

DEFAULT_FRAME = 'earth'


class AppleDatabase:
    """Merges the apple maps of several robots. It has no ROS dependencies."""

    def __init__(self, merge_distance=0.05, frame=DEFAULT_FRAME):
        self.merge_distance = merge_distance
        self.frame = frame
        # Source (robot name, or the file kept from before) -> list of
        # (position, radius, sightings).
        self.maps = {}

    def update(self, source, apples):
        """Replaces the apples of source, given as (position, radius,
        sightings), since each robot publishes all the apples it has mapped."""
        self.maps[source] = [(np.asarray(p, dtype=float), float(r), int(n))
                             for p, r, n in apples]

    def merged(self):
        """Returns the apples of all sources, merging those within
        merge_distance of each other, as dicts with position, radius,
        sightings and seen_by. Positions are averaged weighted by sightings,
        and radii are the weighted median of the known ones."""
        sightings = [(p, r, n, source)
                     for source, apples in sorted(self.maps.items())
                     for p, r, n in apples]
        # The most seen first, so that clusters grow around good estimates.
        sightings.sort(key=lambda s: -s[2])
        clusters = []
        for position, radius, count, source in sightings:
            for cluster in clusters:
                if np.linalg.norm(cluster['sum'] / cluster['sightings'] -
                                  position) <= self.merge_distance:
                    break
            else:
                cluster = {'sum': np.zeros(3), 'sightings': 0, 'radii': [],
                           'seen_by': set()}
                clusters.append(cluster)
            cluster['sum'] = cluster['sum'] + count * position
            cluster['sightings'] += count
            if np.isfinite(radius):
                cluster['radii'].append((radius, count))
            cluster['seen_by'].add(source)
        apples = []
        for cluster in clusters:
            apples.append({
                'position': cluster['sum'] / cluster['sightings'],
                'radius': weighted_median(cluster['radii']),
                'sightings': cluster['sightings'],
                'seen_by': sorted(cluster['seen_by'])})
        # A stable order for readers: along the rows, then up.
        apples.sort(key=lambda a: tuple(np.round(a['position'][[1, 0, 2]], 3)))
        return apples

    def to_yaml(self):
        """Returns the merged apples as the document written to the file."""
        apples = []
        for index, apple in enumerate(self.merged()):
            x, y, z = (round(float(v), 4) for v in apple['position'])
            radius = apple['radius']
            apples.append({
                'id': index,
                'transform': {
                    'translation': {'x': x, 'y': y, 'z': z},
                    'rotation': {'x': 0.0, 'y': 0.0, 'z': 0.0, 'w': 1.0}},
                'shape': {'type': 'sphere',
                          'radius': None if radius is None
                          else round(radius, 4)},
                'sightings': apple['sightings'],
                'seen_by': apple['seen_by']})
        return {'frame': self.frame, 'apples': apples}


def weighted_median(values):
    """Median of (value, weight) pairs, or None if there are none."""
    if not values:
        return None
    values = sorted(values)
    total = sum(w for _, w in values)
    running = 0
    for value, weight in values:
        running += weight
        if running >= total / 2:
            return float(value)
    return float(values[-1][0])


def read_apples(document):
    """Returns the apples of a document written by to_yaml() as (position,
    radius, sightings), with NaN for an unknown radius."""
    apples = []
    for apple in (document or {}).get('apples') or []:
        t = apple['transform']['translation']
        radius = apple.get('shape', {}).get('radius')
        apples.append(((t['x'], t['y'], t['z']),
                       float('nan') if radius is None else radius,
                       apple.get('sightings', 1)))
    return apples


def write_atomically(path, document):
    """Writes the document as YAML to path, replacing it in one step."""
    directory = os.path.dirname(os.path.abspath(path))
    os.makedirs(directory, exist_ok=True)
    handle, temporary = tempfile.mkstemp(dir=directory, suffix='.tmp')
    try:
        with os.fdopen(handle, 'w') as stream:
            yaml.safe_dump(document, stream, default_flow_style=None,
                           sort_keys=False)
        os.replace(temporary, path)
    except BaseException:
        os.unlink(temporary)
        raise


def markers(document):
    """The apples of a document written by to_yaml() as rviz spheres, with
    a default radius of 3 cm where it is unknown."""
    from visualization_msgs.msg import Marker, MarkerArray
    array = MarkerArray(markers=[Marker(action=Marker.DELETEALL)])
    for apple in document['apples']:
        marker = Marker(type=Marker.SPHERE, action=Marker.ADD, id=apple['id'],
                        ns='apples')
        marker.header.frame_id = document['frame']
        t = apple['transform']['translation']
        marker.pose.position.x, marker.pose.position.y, \
            marker.pose.position.z = t['x'], t['y'], t['z']
        marker.pose.orientation.w = 1.0
        diameter = 2 * (apple['shape']['radius'] or 0.03)
        marker.scale.x = marker.scale.y = marker.scale.z = diameter
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = \
            1.0, 0.2, 0.1, 0.9
        array.markers.append(marker)
    return array


def main():
    import rospy
    from quad_manipulator_msgs.msg import AppleArray
    from visualization_msgs.msg import MarkerArray

    rospy.init_node('apple_db')
    robots = rospy.get_param('~robots')
    path = os.path.expanduser(rospy.get_param('~file'))
    write_period = rospy.Duration(rospy.get_param('~write_period', 1.0))
    database = AppleDatabase(rospy.get_param('~merge_distance', 0.05))
    if rospy.get_param('~keep_existing', False) and os.path.exists(path):
        with open(path) as stream:
            document = yaml.safe_load(stream)
        if document and document.get('frame', DEFAULT_FRAME) != database.frame:
            rospy.logfatal('%s is in the frame %s, not %s', path,
                           document['frame'], database.frame)
            return
        database.update('earlier', read_apples(document))
        rospy.loginfo('Keeping %d apples from %s',
                      len(database.maps['earlier']), path)
    marker_pub = rospy.Publisher('apple_db/apples', MarkerArray, queue_size=1,
                                 latch=True)
    state = {'dirty': True, 'written': None}
    # Messages, the timer and shutdown run in different threads.
    lock = threading.Lock()

    def write():
        with lock:
            document = database.to_yaml()
            write_atomically(path, document)
            if not rospy.is_shutdown():
                marker_pub.publish(markers(document))
            state['dirty'] = False
            state['written'] = len(document['apples'])

    def handle(robot, msg):
        if msg.header.frame_id != database.frame:
            rospy.logwarn_throttle(
                10.0, 'Ignoring the apples of %s in the frame %s, not %s',
                robot, msg.header.frame_id, database.frame)
            return
        with lock:
            database.update(robot, [
                ((a.pose.position.x, a.pose.position.y, a.pose.position.z),
                 a.radius, a.sightings) for a in msg.apples])
            state['dirty'] = True

    for robot in robots:
        rospy.Subscriber(robot + '/apple_tracker/apple_map', AppleArray,
                         lambda msg, robot=robot: handle(robot, msg),
                         queue_size=1)

    def tick(_):
        if state['dirty']:
            before = state['written']
            write()
            if state['written'] != before:
                rospy.loginfo('%d apples in %s', state['written'], path)

    rospy.Timer(write_period, tick)
    rospy.on_shutdown(write)
    write()
    rospy.loginfo('Writing the apples that %s map to %s', ', '.join(robots),
                  path)
    rospy.spin()


if __name__ == '__main__':
    main()
