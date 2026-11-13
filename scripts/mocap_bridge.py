#!/usr/bin/env python3
"""Convert Z-up mocap into PX4 external odometry, preview-only unless enabled."""
import argparse
import json
import math
import time

from mocap_preview import multiply, unit_quaternion


def vector3(values):
    if len(values) != 3 or not all(math.isfinite(x) for x in values):
        raise ValueError('expected three finite coordinates')
    return tuple(values)


def rotate(q, vector):
    q = unit_quaternion(q)
    conjugate = (q[0], -q[1], -q[2], -q[3])
    return multiply(multiply(q, (0.0, *vector3(vector))), conjugate)[1:]


def convert(position, orientation, origin, body_to_marker, marker_offset):
    # input orientation takes marker vectors into the streamed Z-up world
    q_marker = unit_quaternion(orientation)
    position = vector3(position)
    origin = vector3(origin)
    offset_world = rotate(q_marker, marker_offset)
    reference_world = tuple(position[i] + offset_world[i] - origin[i] for i in range(3))

    # a half turn about X takes lab forward/left/up into forward/right/down
    # both Y and Z change sign, so this is a rotation rather than a reflection
    world_to_frd = (0.0, 1.0, 0.0, 0.0)
    result_position = rotate(world_to_frd, reference_world)

    # rightmost rotation acts first: aircraft -> marker -> world -> local FRD
    result_orientation = unit_quaternion(multiply(
        multiply(world_to_frd, q_marker), unit_quaternion(body_to_marker)))
    return result_position, result_orientation


class SampleGate:
    def __init__(self, timeout):
        self.timeout = timeout
        self.last_stamp = None

    def check(self, stamp_ns, now_ns):
        age = (now_ns - stamp_ns) / 1e9
        if stamp_ns <= 0 or age < -0.1 or age > self.timeout:
            raise ValueError('stale sample or timestamp outside the Pi clock domain')
        if self.last_stamp is not None and stamp_ns <= self.last_stamp:
            raise ValueError('duplicate/backwards timestamp; restart after correcting the clock')


def fill_odometry(output, position, orientation, stamp_ns, now_ns):
    # DDS clock translation must be verified for the installed PX4 firmware
    # use ROS/system microseconds here, not a guessed PX4 uptime or manual offset
    output.timestamp = now_ns // 1000
    output.timestamp_sample = stamp_ns // 1000
    output.pose_frame = output.POSE_FRAME_FRD
    output.position = list(position)
    output.q = list(orientation)
    output.velocity_frame = output.VELOCITY_FRAME_UNKNOWN

    # we measured a pose, not velocity or confidence, so do not invent these values
    for field in ('velocity', 'angular_velocity', 'position_variance',
                  'orientation_variance', 'velocity_variance'):
        setattr(output, field, [float('nan')] * 3)
    output.reset_counter = 0
    output.quality = -1
    return output


def disarmed_status_fresh(status, received, now_monotonic, now_seconds, disarmed_value):
    if status is None or received is None:
        return False
    age = now_seconds - status.timestamp / 1e6
    return (0 <= now_monotonic - received < 1.0 and -0.1 <= age < 1.0
            and status.arming_state == disarmed_value)


class PublicationGate:
    def __init__(self, rc_flight=False, bench=False):
        self.rc_flight = rc_flight
        self.bench = bench
        self.started_disarmed = False

    def allows(self, fresh_disarmed):
        if self.rc_flight:
            # begin on the ground, then keep aiding the estimator through arming
            # status-link loss must not cut off otherwise valid mocap during flight
            self.started_disarmed = self.started_disarmed or fresh_disarmed
            return self.started_disarmed
        return fresh_disarmed if self.bench else True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', required=True)
    parser.add_argument('--enable-px4', action='store_true')
    parser.add_argument('--bench-estimated-offset', action='store_true',
                        help='allow a documented estimated offset only with fresh disarmed PX4 status')
    parser.add_argument('--rc-flight', action='store_true',
                        help='start disarmed, then keep valid mocap flowing while armed; sends no flight commands')
    parser.add_argument('--accept-estimated-offset', action='store_true',
                        help='explicitly acknowledge the documented approximate offset for RC mode')
    args = parser.parse_args()
    if args.rc_flight and args.bench_estimated_offset:
        parser.error('RC flight and disarmed bench modes are mutually exclusive')
    if args.rc_flight and not args.enable_px4:
        parser.error('--rc-flight requires --enable-px4')
    if args.accept_estimated_offset and not args.rc_flight:
        parser.error('--accept-estimated-offset requires --rc-flight')

    import yaml
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import String
    from px4_msgs.msg import VehicleOdometry, VehicleStatus

    if (args.bench_estimated_offset or args.rc_flight) and getattr(VehicleStatus, 'MESSAGE_VERSION', None) != 1:
        parser.error('RC/bench mode requires the hardware PX4 1.16 message overlay (VehicleStatus version 1)')

    with open(args.config) as stream:
        config = yaml.safe_load(stream)
    origin = vector3(config['origin_world_m'])
    offset = vector3(config['marker_to_reference_m'])
    alignment = unit_quaternion(config['body_frd_to_marker_wxyz'])
    timeout = float(config['timeout_s'])
    if not math.isfinite(timeout) or timeout <= 0:
        raise ValueError('timeout must be finite and positive')
    checks = ('alignment_verified', 'offset_verified', 'tracking_loss_verified',
              'px4_interface_and_clock_verified')
    required = tuple(key for key in checks if not ((args.bench_estimated_offset or args.accept_estimated_offset) and key == 'offset_verified'))
    if args.bench_estimated_offset and not args.enable_px4:
        parser.error('--bench-estimated-offset requires --enable-px4')
    if args.enable_px4 and not all(config.get(key) is True for key in required):
        parser.error('PX4 output requires all commissioning checks in the configuration')
    topic = config['input_topic']
    if not isinstance(topic, str) or not topic.startswith('/vrpn_mocap/'):
        raise ValueError('use a raw /vrpn_mocap/ tracker topic')

    class Bridge(Node):
        def __init__(self):
            super().__init__('mocap_bridge')
            self.gate = SampleGate(timeout)
            self.accepted = 0
            self.rejected = 0
            self.last_received = None
            self.reason = 'waiting for mocap'
            self.preview = self.create_publisher(PoseStamped, '/uam/mocap/px4_pose_preview', 10)
            self.odometry = self.create_publisher(VehicleOdometry, '/uam/mocap/odometry_preview', 10)
            self.status = self.create_publisher(String, '/uam/mocap/bridge_status', 10)
            self.px4 = None
            self.vehicle_status = None
            self.status_received = None
            self.published = 0
            self.publication_gate = PublicationGate(args.rc_flight, args.bench_estimated_offset)
            if args.bench_estimated_offset or args.rc_flight:
                self.vehicle_sub = self.create_subscription(
                    VehicleStatus, '/fmu/out/vehicle_status_v1', self.on_vehicle_status, qos_profile_sensor_data)
            if args.enable_px4:
                self.px4 = self.create_publisher(VehicleOdometry, '/fmu/in/vehicle_visual_odometry', 10)
            self.sub = self.create_subscription(PoseStamped, topic, self.on_pose, qos_profile_sensor_data)
            self.timer = self.create_timer(0.5, self.on_status)
            self.get_logger().info(f'PX4 publication enabled: {args.enable_px4}; input: {topic}')

        def on_vehicle_status(self, msg):
            self.vehicle_status = msg
            self.status_received = time.monotonic()

        def bench_ready(self):
            # an estimated lever arm is allowed for a disarmed bench comparison only
            # require both recent delivery and a timestamp in the synchronized clock domain
            return disarmed_status_fresh(
                self.vehicle_status, self.status_received, time.monotonic(),
                self.get_clock().now().nanoseconds / 1e9, VehicleStatus.ARMING_STATE_DISARMED)

        def on_pose(self, msg):
            now_ns = self.get_clock().now().nanoseconds
            stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            try:
                self.gate.check(stamp_ns, now_ns)
                p, q = msg.pose.position, msg.pose.orientation
                position, orientation = convert((p.x, p.y, p.z), (q.w, q.x, q.y, q.z),
                                                origin, alignment, offset)
            except ValueError as error:
                self.rejected += 1
                self.reason = str(error)
                return

            pose = PoseStamped()
            pose.header.stamp = msg.header.stamp
            pose.header.frame_id = 'mocap_local_frd'
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = position
            pose.pose.orientation.w, pose.pose.orientation.x, pose.pose.orientation.y, pose.pose.orientation.z = orientation
            output = fill_odometry(VehicleOdometry(), position, orientation, stamp_ns, now_ns)
            self.preview.publish(pose)
            self.odometry.publish(output)
            if self.px4 is not None and self.publication_gate.allows(self.bench_ready()):
                self.px4.publish(output)
                self.published += 1
            self.gate.last_stamp = stamp_ns
            self.last_received = time.monotonic()
            self.accepted += 1
            self.reason = 'valid sample'

        def on_status(self):
            # a watchdog reports loss, but never republishes the last pose
            age = None if self.last_received is None else time.monotonic() - self.last_received
            msg = String()
            msg.data = json.dumps({'fresh': age is not None and age <= timeout,
                                   'accepted': self.accepted, 'rejected': self.rejected,
                                   'last_result': self.reason, 'age_s': age,
                                   'px4_output_enabled': args.enable_px4,
                                   'published': self.published,
                                   'bench_estimated_offset': args.bench_estimated_offset,
                                   'rc_flight': args.rc_flight,
                                   'estimated_offset_accepted': args.accept_estimated_offset,
                                   'started_disarmed': self.publication_gate.started_disarmed,
                                   'bench_ready': self.bench_ready() if args.bench_estimated_offset else None,
                                   'commissioning': {key: config.get(key) is True for key in checks}})
            self.status.publish(msg)

    rclpy.init(args=[])
    node = Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
