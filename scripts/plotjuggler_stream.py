#!/usr/bin/env python3
"""Send mocap diagnostic poses to native PlotJuggler as JSON over UDP."""
import argparse
import json
import math
import socket
import time


def pose_packet(message, prefix):
    # keep each source's original timestamp, rather than joining unrelated samples
    p = message.pose.position
    q = message.pose.orientation
    values = {'x': p.x, 'y': p.y, 'z': p.z,
              'qw': q.w, 'qx': q.x, 'qy': q.y, 'qz': q.z}
    if not all(math.isfinite(value) for value in values.values()):
        return None
    packet = {prefix + '_' + key: value for key, value in values.items()}
    packet['timestamp'] = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
    return packet


def odometry_packet(message):
    # retain PX4's native frame and origin rather than silently fitting it to mocap
    packet = {'timestamp': message.timestamp_sample * 1e-6,
              'px4_pose_frame': int(message.pose_frame),
              'px4_reset_counter': int(message.reset_counter)}
    if message.pose_frame == message.POSE_FRAME_NED:
        for axis, value in zip('xyz', message.position):
            if math.isfinite(value):
                packet['px4_ned_' + axis] = float(value)
        for axis, value in zip(('qw', 'qx', 'qy', 'qz'), message.q):
            if math.isfinite(value):
                packet['px4_' + axis] = float(value)
    if message.velocity_frame == message.VELOCITY_FRAME_NED:
        for axis, value in zip('xyz', message.velocity):
            if math.isfinite(value):
                packet['px4_ned_v' + axis] = float(value)
    return packet


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', required=True, help='IP address of the Mac running PlotJuggler')
    parser.add_argument('--port', type=int, default=9870)
    parser.add_argument('--px4', action='store_true', help='include hardware PX4 odometry and estimator flags')
    args = parser.parse_args()
    if not 1 <= args.port <= 65535:
        parser.error('port must be between 1 and 65535')

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import String

    if args.px4:
        from px4_msgs.msg import VehicleOdometry, EstimatorStatusFlags

    class Sender(Node):
        def __init__(self):
            super().__init__('plotjuggler_stream')
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            # plotting must not block ROS callbacks if the laptop disappears
            self.sock.setblocking(False)
            self.destination = (socket.gethostbyname(args.host), args.port)
            self.errors = 0
            self.last_px4 = None
            self.last_flags = None
            self.last_bridge = None
            self.bridge_status_sub = self.create_subscription(
                String, '/uam/mocap/bridge_status', self.send_bridge_status, 10)
            self.freshness_timer = self.create_timer(0.5, self.send_freshness)
            if args.px4:
                self.px4_sub = self.create_subscription(VehicleOdometry,
                    '/fmu/out/vehicle_odometry', self.send_odometry, qos_profile_sensor_data)
                self.flags_sub = self.create_subscription(EstimatorStatusFlags,
                    '/fmu/out/estimator_status_flags', self.send_flags, qos_profile_sensor_data)
            self.subscriptions_owned = []
            for topic, prefix in [('/uam/mocap/raw', 'raw'), ('/uam/mocap/preview', 'preview'),
                                  ('/uam/mocap/px4_pose_preview', 'bridge_frd')]:
                self.subscriptions_owned.append(self.create_subscription(
                    PoseStamped, topic, lambda msg, name=prefix: self.send_pose(msg, name), qos_profile_sensor_data))
            self.status_sub = self.create_subscription(String, '/uam/mocap/status', self.send_status, 10)
            self.get_logger().info(f'plotting only: sending JSON to {self.destination}')

        def send_packet(self, packet):
            try:
                self.sock.sendto(json.dumps(packet, allow_nan=False).encode('utf-8'), self.destination)
            except (OSError, ValueError):
                self.errors += 1
                if self.errors == 1 or self.errors % 500 == 0:
                    self.get_logger().warning(f'plotting packets dropped: {self.errors}')

        def send_pose(self, msg, prefix):
            packet = pose_packet(msg, prefix)
            if packet is not None:
                self.send_packet(packet)

        def send_odometry(self, msg):
            self.last_px4 = time.monotonic()
            self.send_packet(odometry_packet(msg))

        def send_flags(self, msg):
            self.last_flags = time.monotonic()
            packet = {'timestamp': msg.timestamp * 1e-6}
            # these are estimator control flags, not an independent accuracy score
            for field in ('cs_ev_pos', 'cs_ev_hgt', 'cs_ev_yaw', 'cs_ev_vel', 'cs_ev_yaw_fault'):
                packet['px4_' + field] = int(getattr(msg, field))
            self.send_packet(packet)

        def send_bridge_status(self, msg):
            status = json.loads(msg.data)
            self.last_bridge = time.monotonic()
            packet = {'timestamp': self.get_clock().now().nanoseconds * 1e-9}
            for field in ('fresh', 'accepted', 'rejected', 'published', 'bench_ready', 'rc_flight', 'started_disarmed'):
                if status.get(field) is not None:
                    packet['bridge_' + field] = int(status[field])
            self.send_packet(packet)

        def send_freshness(self):
            # these describe message arrival, not camera tracking validity or fusion success
            now = time.monotonic()
            packet = {'timestamp': self.get_clock().now().nanoseconds * 1e-9}
            for name, received in [('px4', self.last_px4), ('px4_flags', self.last_flags),
                                   ('bridge_status', self.last_bridge)]:
                packet[name + '_stream_fresh'] = int(received is not None and now - received < 1.0)
            self.send_packet(packet)

        def send_status(self, msg):
            # plot freshness too, so a frozen line is not mistaken for live tracking
            status = json.loads(msg.data)
            self.send_packet({'timestamp': self.get_clock().now().nanoseconds * 1e-9,
                              'preview_fresh': int(status['fresh']),
                              'preview_rejected': status['rejected']})

    rclpy.init(args=[])
    node = Sender()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.sock.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
