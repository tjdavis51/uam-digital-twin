#!/usr/bin/env python3
"""Test the actual hardware adapter executable using localhost-only synthetic telemetry."""
import os
import signal
import subprocess
import time
import unittest
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from px4_msgs.msg import VehicleStatus, VehicleLandDetected, VehicleCommand, TrajectorySetpoint
from std_srvs.srv import Trigger
from std_msgs.msg import String
from uam_interfaces.msg import EstimatedState, AccelerationYawCommand


class HardwareAdapterTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if os.environ.get('ROS_DOMAIN_ID') != '94' or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
            raise RuntimeError('requires ROS_DOMAIN_ID=94 ROS_LOCALHOST_ONLY=1')
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def test_commissioning_gate(self):
        p = subprocess.run(['ros2', 'run', 'uam_px4', 'hardware_command_adapter_node',
                            '--ros-args', '-p', 'backend:=hardware', '-p', 'enable_flight:=true'],
                           capture_output=True, text=True, timeout=15)
        self.assertNotEqual(p.returncode, 0)
        self.assertIn('commissioning_complete', p.stderr)

    def run_case(self, pilot_override):
        node = Node('hardware_adapter_test')
        pub = {key: node.create_publisher(kind, topic, 10) for key, kind, topic in [
            ('state', EstimatedState, '/uam/state'),
            ('status', VehicleStatus, '/fmu/out/vehicle_status_v1'),
            ('land', VehicleLandDetected, '/fmu/out/vehicle_land_detected'),
            ('command', AccelerationYawCommand, '/uam/command/limited')]}
        commands, setpoints, phases = [], [], []
        node.create_subscription(VehicleCommand, '/fmu/in/vehicle_command', commands.append, 10)
        node.create_subscription(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', setpoints.append, 10)
        node.create_subscription(String, '/uam/adapter/status', lambda m: phases.append(m.data), 10)
        process = subprocess.Popen(['ros2', 'run', 'uam_px4', 'hardware_command_adapter_node',
            '--ros-args', '-p', 'backend:=hardware', '-p', 'commissioning_complete:=true',
            '-p', 'enable_flight:=true'], stdout=subprocess.DEVNULL, stderr=None,
            start_new_session=True)
        state = EstimatedState()
        state.header.frame_id, state.child_frame_id = 'odom', 'base_link'
        state.position.z, state.orientation.w = 0.0, 1.0
        state.time_sync_valid = state.attitude_valid = True
        state.position_xy_valid = state.position_z_valid = True
        state.velocity_xy_valid = state.velocity_z_valid = True
        state.frame_epoch = 7
        status = VehicleStatus()
        status.system_id = 1
        status.arming_state = status.ARMING_STATE_DISARMED
        status.nav_state = status.NAVIGATION_STATE_POSCTL
        status.pre_flight_checks_pass = True
        land = VehicleLandDetected()
        land.landed = True
        command = AccelerationYawCommand()
        command.header.frame_id, command.frame_epoch = 'odom', 7
        command.acceleration.x, command.acceleration.y, command.acceleration.z = 0.1, 0.2, 0.3
        lease = node.create_client(Trigger, '/uam/adapter/lease')
        lease_future = None
        last_lease = 0

        def pump(duration, send_command=True):
            nonlocal lease_future, last_lease
            end = time.monotonic()+duration
            while time.monotonic() < end:
                now = node.get_clock().now()
                state.header.stamp = command.header.stamp = now.to_msg()
                state.sequence_id += 1
                command.sequence_id += 1
                command.valid_until = (now+Duration(seconds=0.15)).to_msg()
                status.timestamp = land.timestamp = now.nanoseconds//1000
                for key, msg in [('state',state),('status',status),('land',land)]:
                    pub[key].publish(msg)
                if send_command:
                    pub['command'].publish(command)
                if lease.service_is_ready() and time.monotonic()-last_lease > 0.2 and (lease_future is None or lease_future.done()):
                    lease_future = lease.call_async(Trigger.Request())
                    last_lease = time.monotonic()
                rclpy.spin_once(node, timeout_sec=0.01)
                time.sleep(0.01)

        def call(action):
            client = node.create_client(Trigger, '/uam/adapter/'+action)
            self.assertTrue(client.wait_for_service(timeout_sec=10))
            future = client.call_async(Trigger.Request())
            deadline = time.monotonic()+3
            while not future.done() and time.monotonic()<deadline:
                pump(0.03)
            self.assertTrue(future.done())
            self.assertTrue(future.result().success, future.result().message)

        try:
            self.assertTrue(lease.wait_for_service(timeout_sec=10))
            pump(0.5)
            call('prepare')
            pump(1.3)
            call('offboard')
            status.nav_state = status.NAVIGATION_STATE_OFFBOARD
            pump(0.2)
            call('arm')
            status.arming_state = status.ARMING_STATE_ARMED
            land.landed = False
            pump(0.2)
            call('acceleration')
            pump(0.2)
            self.assertAlmostEqual(setpoints[-1].acceleration[0], 0.2, places=5)
            self.assertAlmostEqual(setpoints[-1].acceleration[1], 0.1, places=5)
            self.assertAlmostEqual(setpoints[-1].acceleration[2], -0.3, places=5)
            if pilot_override:
                status.nav_state = status.NAVIGATION_STATE_ALTCTL
                pump(0.3)
                count = len(setpoints)
                pump(0.3)
                self.assertEqual(count, len(setpoints))
                self.assertTrue(phases[-1].startswith('fault'))
                self.assertFalse(any(m.command == m.VEHICLE_CMD_NAV_LAND for m in commands))
            else:
                pump(0.5, send_command=False)
                self.assertTrue(any(m.command == m.VEHICLE_CMD_NAV_LAND for m in commands))
                self.assertEqual(phases[-1], 'landing')
        finally:
            os.killpg(process.pid, signal.SIGINT)
            process.wait(timeout=10)
            node.destroy_node()

    def test_sequence_and_stale_command_landing(self):
        self.run_case(False)

    def test_pilot_override_relinquishes(self):
        self.run_case(True)


if __name__ == '__main__':
    unittest.main()
