"""The target map as a ROS node: the topic `targets` and the service `targets/mark`.

It turns detections into the mission frame with the drone's pose at the time of the image, and gives them and
flight/state to map_core.py. It decides nothing itself, and it commands nothing. docs/target-map.md explains it.
"""

import json
import math
from collections import deque

import numpy as np
import rclpy
from flight_interfaces.msg import VehicleState
from geometry_msgs.msg import TransformStamped
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from target_interfaces.msg import Target, TargetList
from target_interfaces.srv import MarkTarget
from tf2_ros import TransformException
from vision_msgs.msg import Detection3DArray

from camera_tools.detections import in_frame
from camera_tools.freshness import AgeLimit
from camera_tools.qos import FLIGHT_HISTORY, MAP_INPUT, OBSERVATIONS
from px4_flight_adapter.image_pose import ImagePose, NoPose

from . import map_core, settings

AIRBORNE = (VehicleState.PHASE_MOVING, VehicleState.PHASE_HOLDING, VehicleState.PHASE_HOVERING)
CLOSED = (VehicleState.PHASE_IDLE, VehicleState.PHASE_HANDED_OVER)
WAIT_FOR_POSE_S = 1.5  # an image whose pose is still unknown after this is dropped
NO_IMAGES_S = 5.0  # in the air without a single answer of the detector, the log says so
LATE_S = 5.0  # an image from longer ago than this was stamped by another clock


# TF and detections can come from another clock. Allow the map's usual skew.
IMAGE_AGE = AgeLimit(LATE_S, map_core.AHEAD)
POSE_AGE = AgeLimit(map_core.STATE_MAX_AGE, map_core.AHEAD)


def seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def stamp(t):
    return Time(nanoseconds=round(t * 1e9)).to_msg()


def drone(msg):
    """flight/state in the words of the map."""
    return map_core.Drone(
        msg.mission_id,
        first=msg.last_sequence == 0,
        airborne=msg.phase in AIRBORNE,
        landing=msg.phase == VehicleState.PHASE_LANDING,
        closed=msg.mission_ending or msg.phase in CLOSED,
        epoch=msg.estimate_epoch,
        guessing=msg.dead_reckoning or not msg.position_valid,
        stamp=seconds(msg.header.stamp),
        jumped=seconds(msg.last_jump),
    )


def image(msg, transform, late=0.0):
    """The detections of one image in the mission frame. transform: from the camera to mission at its time."""
    pose = TransformStamped(transform=transform)
    at = (transform.translation.x, transform.translation.y, transform.translation.z)
    found = []
    for detection in msg.detections:
        if not detection.results:
            continue
        result = in_frame(detection, pose, msg.header).results[0]
        p = result.pose.pose.position
        place = (p.x, p.y, p.z)
        covariance = np.asarray(result.pose.covariance).reshape(6, 6)[:3, :3]
        if not (np.isfinite(place).all() and np.isfinite(covariance).all()):
            continue
        side = (float(covariance[0, 0]), float(covariance[0, 1]), float(covariance[1, 1]))
        found.append(map_core.Detection(result.hypothesis.class_id, place, side, float(covariance[2, 2])))
    return map_core.Image(seconds(msg.header.stamp), tuple(map(float, at)), tuple(found), late)


class TargetMapNode(Node):
    def __init__(self):
        super().__init__('target_map')
        # One text with every setting, so that nothing can be left out or go to a name that nobody reads.
        given = self.declare_parameter('settings', '{}').value
        # ROS says nothing about a parameter that nobody declares, such as a misspelled `settings`.
        for name in self._parameter_overrides:
            if not self.has_parameter(name) and not name.startswith('qos_overrides.'):
                raise ValueError(f'unknown parameter: {name}')
        self.get_logger().info(f'runs with: {given}')
        self.settings = settings.parse(json.loads(given))
        for line in settings.warnings(self.settings):
            self.get_logger().warning(line)
        self.map = map_core.TargetMap(self.settings)
        self.poses = ImagePose(self)
        self.pending = deque(maxlen=200)  # images that wait for the pose of their time
        self.answered = 0.0  # when the detector last sent something
        self.seen_t = 0.0  # the stamp of its newest message
        self.named = set()  # classes that the log has said something about
        self.published = None  # what the last list said about the map itself
        self.publisher = self.create_publisher(TargetList, 'targets', OBSERVATIONS)
        self.create_subscription(VehicleState, 'flight/state', self.on_state, FLIGHT_HISTORY)
        self.create_subscription(Detection3DArray, self.settings.detections, self.on_detections, MAP_INPUT)
        self.create_service(MarkTarget, 'targets/mark', self.on_mark)
        # The computer's clock: the list must also go on while the simulator stands.
        wall = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.05, self.take_images, clock=wall)
        self.create_timer(0.15, self.publish, clock=wall)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_state(self, msg):
        mission, open_before, seen = self.map.mission, not self.map.why, set(self.map.classes)
        self.map.state(self.now(), drone(msg))
        if open_before and (self.map.why or self.map.mission != mission):
            self.report_unused(seen)
        if self.published != self.news():
            self.publish()

    def news(self):
        """What a list has to say at once when it changes."""
        return self.map.mission, self.map.why, self.map.epoch, self.map.flying, self.map.guessing

    def report_unused(self, seen):
        """A class that has settings and was never seen is often a mistake in its name."""
        if not seen:
            return  # nothing was seen at all, so this says nothing about the names
        for name in sorted(self.settings.classes.keys() - seen):
            self.get_logger().warning(
                f'target_map.targets.{name}: this mission saw no target of the class. It saw: {", ".join(sorted(seen))}'
            )

    def on_detections(self, msg):
        if seconds(msg.header.stamp) < self.seen_t:  # one detector sends in order: its camera's clock went back
            self.map.watch_again()
        self.answered, self.seen_t = self.now(), seconds(msg.header.stamp)
        self.pending.append(msg)

    def take_images(self):
        if not self.map.flying:
            self.answered = self.now()  # silence counts from when the drone is in the air
        while self.pending:
            msg = self.pending[0]
            off = seconds(msg.header.stamp) - self.now()
            if not IMAGE_AGE.accepts(-off):
                self.pending.popleft()  # waiting for its pose would hold up every image behind it
                self.map.clocks_differ(self.now())
                self.get_logger().warning(
                    f'image not used: it is stamped {abs(off):.1f} s {"after" if off > 0 else "before"} the clock here. '
                    'Do the camera and this computer have the same clock?',
                    throttle_duration_sec=5.0,
                )
                continue
            try:
                pose = self.poses.look_up('mission', msg.header.frame_id, msg.header.stamp)
            except NoPose as why:
                if str(why).startswith('too early') and self.now() - seconds(msg.header.stamp) < WAIT_FOR_POSE_S:
                    return  # in order: a later image waits behind this one
                self.pending.popleft()
                self.get_logger().info(f'image not used: {why}', throttle_duration_sec=5.0)
                continue
            self.pending.popleft()
            seen = image(msg, pose.transform, -off)
            if self.map.image(seen):
                self.name_classes()
                self.publish()
        if self.map.flying and self.now() - self.answered > NO_IMAGES_S:
            self.get_logger().warning(
                f'nothing arrives on {self.settings.detections}: the map sees nothing. Is the detector running?',
                throttle_duration_sec=10.0,
            )

    def name_classes(self):
        for name in sorted(self.map.classes - self.named):
            self.named.add(name)
            whose = 'settings of its own' if name in self.settings.classes else 'the settings of targets.default'
            self.get_logger().info(f'class {name}: {whose}')

    def on_mark(self, request, response):
        response.revision, response.message = self.map.mark(request.mission_id, request.id, request.mark)
        response.accepted = response.revision > 0
        if response.accepted:
            self.publish()
        return response

    def here(self):
        """Where the drone is now in mission, or None if TF has nothing from just now."""
        try:
            found = self.poses.buffer.lookup_transform('mission', 'base_link', Time())
        except TransformException:
            return None
        if not POSE_AGE.accepts(self.now() - seconds(found.header.stamp)):
            return None
        t = found.transform.translation
        return t.x, t.y, t.z

    def publish(self):
        now, here = self.now(), self.here()
        self.map.drone_at(here)  # a landing is judged by where the drone is now, not where it was in the last image
        msg = TargetList(mission_id=self.map.mission, estimate_epoch=self.map.epoch, revision=self.map.revision)
        msg.header.stamp, msg.header.frame_id = stamp(now), 'mission'
        msg.reason = self.map.usable(now)
        msg.usable = not msg.reason
        found = self.map.confirmed()
        if here:
            found.sort(key=lambda e: math.dist(e.place[:2], here[:2]))
        msg.targets = [self.entry(e, now) for e in found]
        self.publisher.publish(msg)
        self.published = self.news()

    def entry(self, e, now):
        out = Target(id=e.id, class_id=e.cls, mark=e.mark, verified=e.verified, heading=math.nan)
        out.place.x, out.place.y, out.place.z = map(float, e.place)
        out.sideways_m, out.height_m = self.map.errors(e, now)
        out.last_seen = stamp(e.t)
        out.code, out.reason = self.map.judge(e.id, now)
        out.may_land = out.code == map_core.OK
        out.may_land_until = stamp(self.map.yes_until(e))
        return out


def main():
    rclpy.init()
    try:
        rclpy.spin(TargetMapNode())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
