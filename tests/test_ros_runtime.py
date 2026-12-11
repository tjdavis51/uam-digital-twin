#!/usr/bin/env python3
"""Exercise controller failure behavior on an isolated ROS domain, without PX4.
Run after sourcing the project: ROS_DOMAIN_ID=91 python3 tests/test_ros_runtime.py
"""
import os
import signal
import subprocess
import time
import unittest

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger
from uam_interfaces.msg import EstimatedState, AccelerationYawCommand


# exercise real node executables with synthetic messages in an isolated ROS domain
class ControllerRuntimeTest(unittest.TestCase):

    # verify healthy hold, then verify command publication stops on stale or reset state
    def test_hold_then_stale_and_reset(self):
        self.assertNotEqual(os.environ.get('ROS_DOMAIN_ID', '0'), '0', 'Use an isolated test domain')

        # create a test publisher instead of connecting this test to PX4
        rclpy.init()
        node = Node('controller_test')
        publisher = node.create_publisher(EstimatedState, '/uam/state', 10)
        commands = []
        node.create_subscription(AccelerationYawCommand, '/uam/command/limited', lambda m: commands.append(m), 10)

        # use a separate process group so cleanup stops ros2 and its child executable
        process = subprocess.Popen(['ros2', 'run', 'uam_control', 'controller_node'],
                                   stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, start_new_session=True)
        client = node.create_client(Trigger, '/uam/controller/hold')

        # construct a valid ENU state one meter above the origin
        state = EstimatedState()
        state.header.frame_id = 'odom'
        state.child_frame_id = 'base_link'
        state.orientation.w = 1.0
        state.position.z = 1.0
        state.time_sync_valid = state.attitude_valid = True
        state.position_xy_valid = state.position_z_valid = True
        state.velocity_xy_valid = state.velocity_z_valid = True
        state.frame_epoch = 7


        # publish synthetic samples while allowing subscription and service callbacks to run
        def pump(seconds, send=True):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                if send:
                    state.header.stamp = node.get_clock().now().to_msg()
                    state.sequence_id += 1
                    publisher.publish(state)
                rclpy.spin_once(node, timeout_sec=0.02)


        # keep supplying state while waiting for the hold initialization response
        def hold():
            future = client.call_async(Trigger.Request())
            end = time.monotonic() + 3
            while not future.done() and time.monotonic() < end:
                pump(0.04)
            self.assertTrue(future.done())
            self.assertTrue(future.result().success)

        try:
            self.assertTrue(client.wait_for_service(timeout_sec=10))
            pump(0.5)
            hold()
            pump(0.5)
            self.assertGreater(len(commands), 3)
            self.assertAlmostEqual(commands[-1].acceleration.z, 0.0)
            # stop the source. Once the timeout passes, no new command may appear
            pump(0.6, send=False)
            count = len(commands)
            pump(0.3, send=False)
            self.assertEqual(count, len(commands))
            # recover explicitly, then change the frame epoch during the run
            pump(0.3)
            hold()
            pump(0.2)
            state.frame_epoch += 1
            pump(0.2)
            count = len(commands)
            pump(0.3)
            self.assertEqual(count, len(commands))

        # always stop the child process, even if an assertion failed
        finally:
            os.killpg(process.pid, signal.SIGINT)
            process.communicate(timeout=10)
            node.destroy_node()
            rclpy.shutdown()


    # verify segment identity, endpoint continuity, rejection, and completion on the real node
    def run_xyz_sequence(self, mode):
        from uam_interfaces.srv import RetreatEarly, StartSegment
        from uam_interfaces.msg import TrajectoryReference
        self.assertNotEqual(os.environ.get('ROS_DOMAIN_ID', '0'), '0')
        rclpy.init()
        node = Node('segment_test')
        publisher = node.create_publisher(EstimatedState, '/uam/state', 10)
        references, commands = [], []
        node.create_subscription(AccelerationYawCommand, "/uam/command/limited", commands.append, 10)
        node.create_subscription(TrajectoryReference, '/uam/reference', references.append, 10)
        process = subprocess.Popen(['ros2', 'run', 'uam_control', 'controller_node', '--ros-args', '-p', f'tracking_mode:={mode}'],
                                   stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, start_new_session=True)
        hold = node.create_client(Trigger, '/uam/controller/hold')
        segment = node.create_client(StartSegment, '/uam/controller/start_segment')
        retreat = node.create_client(RetreatEarly, '/uam/controller/retreat_early')
        state = EstimatedState()
        state.header.frame_id = 'odom'
        state.child_frame_id = 'base_link'
        state.orientation.w = 1.0
        state.position.z = 1.0
        state.time_sync_valid = state.attitude_valid = True
        state.position_xy_valid = state.position_z_valid = True
        state.velocity_xy_valid = state.velocity_z_valid = True
        state.frame_epoch = 7

        def pump(seconds):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                state.header.stamp = node.get_clock().now().to_msg()
                publisher.publish(state)
                rclpy.spin_once(node, timeout_sec=.01)

        def call(client, request):
            future = client.call_async(request)
            deadline = time.monotonic() + 3
            while not future.done() and time.monotonic() < deadline:
                pump(.03)
            self.assertTrue(future.done())
            return future.result()

        def request(name, end, duration=2.0, kind='smooth_move', epoch=7):
            r = StartSegment.Request()
            r.segment_id = name
            r.trajectory_type = kind
            r.frame_epoch = epoch
            r.endpoint.x, r.endpoint.y, r.endpoint.z = map(float, end)
            r.duration_s = duration
            return r

        try:
            self.assertTrue(hold.wait_for_service(timeout_sec=10))
            self.assertTrue(segment.wait_for_service(timeout_sec=10))
            pump(.3)
            self.assertFalse(call(segment, request('early', [.1, .1, 1])).success)
            self.assertTrue(call(hold, Trigger.Request()).success)
            pump(1.1)
            self.assertFalse(call(segment, request('bad-frame', [.1,.1,1], epoch=8)).success)
            self.assertFalse(call(segment, request('bad-path', [20,0,1])).success)
            self.assertFalse(call(segment, request('bad-speed', [.1,.1,1], duration=.01)).success)
            self.assertFalse(call(segment, request('bad-type', [0,0,1], kind='circle')).success)
            self.assertTrue(call(segment, request('out', [.1,-.1,1.05])).success)
            self.assertFalse(call(segment, request('busy', [0,0,1])).success)
            pump(2.2)
            self.assertEqual(references[-1].segment_id, 'out')
            self.assertTrue(references[-1].segment_complete)
            self.assertAlmostEqual(references[-1].position.x, .1)
            self.assertAlmostEqual(references[-1].position.y, -.1)
            self.assertAlmostEqual(references[-1].position.z, 1.05)
            self.assertAlmostEqual(references[-1].velocity.x, 0)
            count = len(references)
            pump(.2)
            self.assertGreater(len(references), count, 'endpoint reference must continue')
            state.position.x, state.position.y, state.position.z = .11, -.1, 1.05
            pump(.1)
            self.assertTrue(call(segment, request('hold-end', [.1,-.1,1.05], .2, 'hold')).success)
            pump(.3)
            self.assertAlmostEqual(references[-1].position.x, .1, msg='do not recapture noisy state')
            maneuver = request('approach-retreat', [.1,-.1,1.05], 1., 'approach_retreat')
            maneuver.turnaround.x, maneuver.turnaround.y, maneuver.turnaround.z = .2, -.1, 1.05
            maneuver.retreat_duration_s = .01
            self.assertFalse(call(segment, maneuver).success)
            maneuver.retreat_duration_s = 1.
            self.assertTrue(call(segment, maneuver).success)
            pump(1.25)
            self.assertEqual(references[-1].segment_id, 'approach-retreat')
            self.assertFalse(references[-1].segment_complete)
            self.assertLess(references[-1].velocity.x, 0)
            pump(1.)
            self.assertTrue(references[-1].segment_complete)
            self.assertAlmostEqual(references[-1].position.x, .1)
            self.assertTrue(retreat.wait_for_service(timeout_sec=5))
            maneuver.segment_id = 'early-retreat'
            maneuver.duration_s = 2.
            self.assertTrue(call(segment, maneuver).success)
            trigger = RetreatEarly.Request()
            trigger.segment_id = maneuver.segment_id
            trigger.frame_epoch = 7
            trigger.valid_until_ns = node.get_clock().now().nanoseconds - 1
            self.assertFalse(call(retreat, trigger).success)
            # Trigger inside the last 0.4 s, where the old controller declined.
            deadline = time.monotonic() + 3.
            while time.monotonic() < deadline and (
                    references[-1].segment_id != 'early-retreat' or references[-1].trajectory_time_s < 1.68):
                pump(.01)
            self.assertEqual(references[-1].segment_id, 'early-retreat')
            self.assertGreaterEqual(references[-1].trajectory_time_s, 1.68)
            trigger.valid_until_ns = node.get_clock().now().nanoseconds + 90_000_000
            response = call(retreat, trigger)
            self.assertTrue(response.success, response.message)
            self.assertLess(float(response.message.split()[-2]), .4)
            pump(.55)
            self.assertEqual(references[-1].segment_id, 'early-retreat')
            self.assertFalse(references[-1].segment_complete)
            self.assertLess(references[-1].velocity.x, 0)
            pump(1.)
            self.assertTrue(references[-1].segment_complete)
            self.assertAlmostEqual(references[-1].position.x, .1)
            self.assertTrue(call(segment, request('return', [0,0,1])).success)
            pump(2.2)
            self.assertEqual(references[-1].tracking_mode, mode)
            if mode == 'px4_tracking':
                self.assertEqual(commands, [], 'PX4 tracking must not publish PD commands')
            else:
                self.assertGreater(len(commands), 0)
            self.assertEqual(references[-1].segment_id, 'return')
            self.assertTrue(references[-1].segment_complete)
            self.assertAlmostEqual(references[-1].position.x, 0)
        finally:
            os.killpg(process.pid, signal.SIGINT)
            process.communicate(timeout=10)
            node.destroy_node()
            rclpy.shutdown()


    def test_xyz_sequence_external_pd(self):
        self.run_xyz_sequence('external_pd')

    def test_xyz_sequence_px4_tracking(self):
        self.run_xyz_sequence('px4_tracking')


    # stand in for PX4 status and inspect the adapter outputs without an aircraft
    def test_command_expiry_stops_heartbeat_and_requests_land(self):
        self.assertNotEqual(os.environ.get('ROS_DOMAIN_ID', '0'), '0')
        from px4_msgs.msg import VehicleStatus, VehicleLandDetected, VehicleCommand, OffboardControlMode
        rclpy.init()
        node = Node('adapter_test')
        state_pub = node.create_publisher(EstimatedState, '/uam/state', 10)
        status_pub = node.create_publisher(VehicleStatus, '/fmu/out/vehicle_status_v1', 10)
        land_pub = node.create_publisher(VehicleLandDetected, '/fmu/out/vehicle_land_detected', 10)
        acceleration_pub = node.create_publisher(AccelerationYawCommand, '/uam/command/limited', 10)

        # collect outgoing messages to verify heartbeat stop and landing requests
        heartbeats, commands = [], []
        node.create_subscription(OffboardControlMode, '/fmu/in/offboard_control_mode', lambda m: heartbeats.append(m), 10)
        node.create_subscription(VehicleCommand, '/fmu/in/vehicle_command', lambda m: commands.append(m), 10)
        process = subprocess.Popen(['ros2', 'run', 'uam_px4', 'command_adapter_node', '--ros-args', '-p', 'enable_flight:=true'],
                                   stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, start_new_session=True)
        state = EstimatedState()
        state.header.frame_id = 'odom'
        state.child_frame_id = 'base_link'
        state.orientation.w = 1.0
        state.position.z = 1.0
        state.time_sync_valid = state.attitude_valid = True
        state.position_xy_valid = state.position_z_valid = True
        state.velocity_xy_valid = state.velocity_z_valid = True
        state.frame_epoch = 8
        status = VehicleStatus()
        status.system_id = 1
        status.arming_state = VehicleStatus.ARMING_STATE_DISARMED
        status.pre_flight_checks_pass = True
        land = VehicleLandDetected()
        land.landed = True
        clients = {action: node.create_client(Trigger, '/uam/adapter/' + action)
                   for action in ['lease', 'prepare', 'offboard', 'arm', 'acceleration']}
        lease_future = None
        command_sequence = 0


        # continue publishing healthy state and lease while independently controlling command arrival
        def pump(seconds, send_command=True, renew_lease=True):
            nonlocal lease_future, command_sequence
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                now = node.get_clock().now()
                state.header.stamp = now.to_msg()
                state_pub.publish(state)
                status.timestamp = now.nanoseconds // 1000
                status_pub.publish(status)
                land.timestamp = status.timestamp
                land_pub.publish(land)
                if renew_lease and clients['lease'].service_is_ready() and (lease_future is None or lease_future.done()):
                    lease_future = clients['lease'].call_async(Trigger.Request())
                if send_command:
                    command_sequence += 1
                    c = AccelerationYawCommand()
                    c.header.stamp = now.to_msg()
                    c.header.frame_id = 'odom'
                    c.valid_until = (now + rclpy.duration.Duration(seconds=0.15)).to_msg()
                    c.frame_epoch = state.frame_epoch
                    c.sequence_id = command_sequence
                    acceleration_pub.publish(c)
                rclpy.spin_once(node, timeout_sec=0.02)


        # request each phase and assert that its preconditions were satisfied
        def call(action):
            self.assertTrue(clients[action].wait_for_service(timeout_sec=10))
            future = clients[action].call_async(Trigger.Request())
            end = time.monotonic() + 3
            while not future.done() and time.monotonic() < end:
                pump(0.04)
            self.assertTrue(future.done())
            self.assertTrue(future.result().success, future.result().message)

        try:
            self.assertTrue(clients['prepare'].wait_for_service(timeout_sec=10))
            pump(0.5)
            call('prepare')
            pump(1.4)
            call('offboard')

            # simulate PX4 confirming the mode requested by the adapter
            status.nav_state = VehicleStatus.NAVIGATION_STATE_OFFBOARD
            pump(0.1)
            call('arm')
            status.arming_state = VehicleStatus.ARMING_STATE_ARMED
            land.landed = False
            pump(0.2)
            call('acceleration')
            pump(0.2)
            self.assertTrue(any(h.acceleration for h in heartbeats))

            # stop only the acceleration stream so command expiry is the failure under test
            pump(0.4, send_command=False)
            count = len(heartbeats)
            pump(0.3, send_command=False)
            self.assertEqual(count, len(heartbeats), 'Heartbeat must stop after expired command')
            self.assertTrue(any(c.command == VehicleCommand.VEHICLE_CMD_NAV_LAND for c in commands))
            self.assertFalse(any(c.command == VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM and c.param1 == 0
                                 for c in commands), 'Never force disarm in flight')
        finally:
            os.killpg(process.pid, signal.SIGINT)
            process.communicate(timeout=10)
            node.destroy_node()
            rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()
