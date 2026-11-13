#!/usr/bin/env python3
"""Receive a mocap pose and preview a world-frame rotation, without any PX4 output."""
import argparse
import json
import math
import time


def unit_quaternion(q):
    # use Hamilton w,x,y,z internally, regardless of ROS field order
    if len(q) != 4 or not all(math.isfinite(x) for x in q):
        raise ValueError('quaternion must have four finite components')
    norm = math.sqrt(sum(x * x for x in q))
    if abs(norm - 1.0) > 0.05:
        raise ValueError('quaternion must be approximately unit length')
    return tuple(x / norm for x in q)


def multiply(a, b):
    # composition applies b first, then a
    w, x, y, z = a
    v, i, j, k = b
    return (w*v-x*i-y*j-z*k, w*i+x*v+y*k-z*j,
            w*j-x*k+y*v+z*i, w*k+x*j-y*i+z*v)


def convert_pose(position, orientation, rotation):
    # rotate the world basis while leaving the tracked marker body's axes alone
    # this is not yet an alignment between the marker body and the aircraft body
    if len(position) != 3 or not all(math.isfinite(x) for x in position):
        raise ValueError('position must have three finite components')
    rotation = unit_quaternion(rotation)
    orientation = unit_quaternion(orientation)
    conjugate = (rotation[0], -rotation[1], -rotation[2], -rotation[3])
    vector = multiply(multiply(rotation, (0.0, *position)), conjugate)
    return vector[1:], unit_quaternion(multiply(rotation, orientation))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input-topic', required=True)
    parser.add_argument('--config', required=True)
    args = parser.parse_args()

    # keep ROS imports here so the conversion tests also run on a Mac without ROS
    import yaml
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped
    from std_msgs.msg import String

    with open(args.config) as stream:
        config = yaml.safe_load(stream)
    rotation = unit_quaternion(config['world_rotation_wxyz'])
    frame = config['preview_frame']
    timeout = float(config['timeout_s'])
    if not math.isfinite(timeout) or timeout <= 0 or not isinstance(frame, str) or not frame:
        raise ValueError('invalid preview frame or timeout')
    if args.input_topic.startswith('/uam/'):
        raise ValueError('input must be the raw receiver topic, not a preview output')

    class Preview(Node):
        def __init__(self):
            super().__init__('mocap_preview')
            self.raw_pub = self.create_publisher(PoseStamped, '/uam/mocap/raw', 10)
            self.pose_pub = self.create_publisher(PoseStamped, '/uam/mocap/preview', 10)
            self.status_pub = self.create_publisher(String, '/uam/mocap/status', 10)
            self.accepted = 0
            self.rejected = 0
            self.last_stamp = None
            self.last_received = None
            self.last_reason = 'waiting for first pose'
            self.sub = self.create_subscription(PoseStamped, args.input_topic,
                                                self.on_pose, qos_profile_sensor_data)
            self.timer = self.create_timer(0.5, self.publish_status)
            self.get_logger().info('preview only: no PX4 publishers; marker-body alignment unverified')

        def on_pose(self, msg):
            # relay the original sample even if validation rejects it, so we can inspect it
            self.raw_pub.publish(msg)
            stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            age = (self.get_clock().now().nanoseconds - stamp) / 1e9
            try:
                # the receiver currently stamps on the Pi's clock, not the camera clock
                # this checks receiver sample age, not end-to-end capture latency
                if stamp <= 0 or age < -0.1 or age > timeout:
                    raise ValueError('sample timestamp is stale or outside the Pi clock domain')
                if self.last_stamp is not None and stamp <= self.last_stamp:
                    raise ValueError('duplicate or backwards sample timestamp')
                p = msg.pose.position
                q = msg.pose.orientation
                position, orientation = convert_pose((p.x, p.y, p.z), (q.w, q.x, q.y, q.z), rotation)
            except ValueError as error:
                self.rejected += 1
                self.last_reason = str(error)
                return

            result = PoseStamped()
            result.header.stamp = msg.header.stamp
            result.header.frame_id = frame
            result.pose.position.x, result.pose.position.y, result.pose.position.z = position
            result.pose.orientation.w, result.pose.orientation.x, result.pose.orientation.y, result.pose.orientation.z = orientation
            self.pose_pub.publish(result)
            self.last_stamp = stamp
            self.last_received = time.monotonic()
            self.accepted += 1
            self.last_reason = 'valid preview sample'

        def publish_status(self):
            # never republish an old pose to make an interrupted stream look alive
            age = None if self.last_received is None else time.monotonic() - self.last_received
            status = {'input_topic': args.input_topic, 'preview_frame': frame,
                      'fresh': age is not None and age <= timeout,
                      'seconds_since_valid_pose': age, 'accepted': self.accepted,
                      'rejected': self.rejected, 'last_result': self.last_reason,
                      'aircraft_alignment_verified': False, 'px4_output_enabled': False}
            msg = String()
            msg.data = json.dumps(status)
            self.status_pub.publish(msg)

    rclpy.init(args=[])
    node = Preview()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
