#!/usr/bin/env python3
"""Test the actual hardware adapter executable using localhost-only synthetic telemetry."""
import math
import os
import signal
import subprocess
import time
import unittest
import rclpy
from rclpy.node import Node
from rclpy.duration import Duration
from px4_msgs.msg import VehicleStatus, VehicleLandDetected, VehicleCommand, TrajectorySetpoint, BatteryStatus, OffboardControlMode
from std_srvs.srv import Trigger
from std_msgs.msg import String
from uam_interfaces.msg import EstimatedState, AccelerationYawCommand, TrajectoryReference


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

    def run_case(self, pilot_override=False, mode="external_pd", fault="stale", advisory=False, charge_advisory=False):
        node = Node('hardware_adapter_test')
        pub = {key: node.create_publisher(kind, topic, 10) for key, kind, topic in [
            ('state', EstimatedState, '/uam/state'),
            ('status', VehicleStatus, '/fmu/out/vehicle_status_v1'),
            ('land', VehicleLandDetected, '/fmu/out/vehicle_land_detected'),
            ('reference', TrajectoryReference, '/uam/reference'),
            ('battery', BatteryStatus, '/fmu/out/battery_status'),
            ('command', AccelerationYawCommand, '/uam/command/limited')]}
        commands, setpoints, phases, heartbeats = [], [], [], []
        node.create_subscription(OffboardControlMode, "/fmu/in/offboard_control_mode", heartbeats.append, 10)
        node.create_subscription(VehicleCommand, '/fmu/in/vehicle_command', commands.append, 10)
        node.create_subscription(TrajectorySetpoint, '/fmu/in/trajectory_setpoint', setpoints.append, 10)
        node.create_subscription(String, '/uam/adapter/status', lambda m: phases.append(m.data), 10)
        process = subprocess.Popen(['ros2', 'run', 'uam_px4', 'hardware_command_adapter_node',
            '--ros-args', '-p', 'backend:=hardware', '-p', 'commissioning_complete:=true',
            '-p', 'enable_flight:=true', '-p', f'tracking_mode:={mode}',
            '-p', f'abort_on_low_battery_warning:={str(not advisory).lower()}',
            '-p', f'abort_on_battery_charge_warning:={str(not charge_advisory).lower()}',
            '-p', 'minimum_battery_remaining:=0.15'], stdout=subprocess.DEVNULL, stderr=None,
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
        reference = TrajectoryReference()
        reference.header.frame_id, reference.frame_epoch = 'odom', 7
        reference.tracking_mode = mode
        reference.segment_id = 'test-hold'
        reference.position.x, reference.position.y, reference.position.z = .03, .04, .05
        reference.velocity.x, reference.velocity.y, reference.velocity.z = .1, -.2, .3
        reference.acceleration.x, reference.acceleration.y, reference.acceleration.z = -.3, .2, .1
        reference.yaw, reference.yaw_rate = .4, .1
        battery = BatteryStatus()
        battery.id, battery.connected = 1, True
        battery.voltage_v, battery.remaining = 16.0, .9
        send_battery = True
        lease = node.create_client(Trigger, '/uam/adapter/lease')
        lease_future = None
        last_lease = 0

        def pump(duration, send_command=True):
            nonlocal lease_future, last_lease
            end = time.monotonic()+duration
            while time.monotonic() < end:
                now = node.get_clock().now()
                state.header.stamp = command.header.stamp = reference.header.stamp = now.to_msg()
                state.sequence_id += 1
                command.sequence_id += 1
                reference.sequence_id += 1
                reference.valid_until = (now+Duration(seconds=0.15)).to_msg()
                command.valid_until = (now+Duration(seconds=0.15)).to_msg()
                status.timestamp = land.timestamp = battery.timestamp = now.nanoseconds//1000
                for key, msg in [('state',state),('status',status),('land',land)]:
                    pub[key].publish(msg)
                if send_battery:
                    pub['battery'].publish(battery)
                # send PD even in tracking mode to prove it cannot override the reference
                if mode == 'px4_tracking':
                    pub['command'].publish(command)
                if send_command:
                    pub['command'].publish(command)
                    pub['reference'].publish(reference)
                if lease.service_is_ready() and time.monotonic()-last_lease > 0.2 and (lease_future is None or lease_future.done()):
                    lease_future = lease.call_async(Trigger.Request())
                    last_lease = time.monotonic()
                # drain the subscribed setpoint, heartbeat and phase streams
                # one callback per loop falls behind their combined publication rate
                for _ in range(10):
                    rclpy.spin_once(node, timeout_sec=0.0)
                time.sleep(0.01)

        def call(action, success=True):
            client = node.create_client(Trigger, '/uam/adapter/'+action)
            self.assertTrue(client.wait_for_service(timeout_sec=10))
            future = client.call_async(Trigger.Request())
            deadline = time.monotonic()+3
            while not future.done() and time.monotonic()<deadline:
                pump(0.03)
            self.assertTrue(future.done())
            self.assertEqual(future.result().success, success, future.result().message)

        try:
            self.assertTrue(lease.wait_for_service(timeout_sec=10))
            pump(0.5)
            # a failed battery still blocks preparation under either charge policy
            battery.warning = 4 if charge_advisory else 3
            pump(.1)
            call('prepare', success=False)
            battery.warning = 0
            pump(.1)
            call('prepare')
            pump(1.3)
            call('offboard')
            status.nav_state = status.NAVIGATION_STATE_OFFBOARD
            pump(0.2)
            call('arm')
            status.arming_state = status.ARMING_STATE_ARMED
            land.landed = False
            pump(0.2)
            if mode == 'px4_tracking':
                call('acceleration', success=False)
                reference.tracking_mode = 'external_pd'
                pump(.1)
                call('track', success=False)
                reference.tracking_mode = mode
                pump(.1)
                call('track')
            else:
                call('track', success=False)
                call('acceleration')
            pump(0.2)
            if mode == 'px4_tracking':
                self.assertTrue(heartbeats[-1].position)
                self.assertFalse(heartbeats[-1].acceleration)
                for actual, expected in zip(setpoints[-1].velocity, [-.2,.1,-.3]):
                    self.assertAlmostEqual(actual, expected, places=5)
                for actual, expected in zip(setpoints[-1].acceleration, [.2,-.3,-.1]):
                    self.assertAlmostEqual(actual, expected, places=5)
                self.assertAlmostEqual(setpoints[-1].yaw, math.pi/2-.4, places=5)
                self.assertAlmostEqual(setpoints[-1].yawspeed, -.1, places=5)
                for actual, expected in zip(setpoints[-1].position, [.04,.03,-.05]):
                    self.assertAlmostEqual(actual, expected, places=5)
            else:
                self.assertTrue(heartbeats[-1].acceleration)
                self.assertFalse(heartbeats[-1].position)
                self.assertTrue(all(math.isnan(x) for x in setpoints[-1].position))
                self.assertAlmostEqual(setpoints[-1].acceleration[0], 0.2, places=5)
                self.assertAlmostEqual(setpoints[-1].acceleration[1], 0.1, places=5)
                self.assertAlmostEqual(setpoints[-1].acceleration[2], -0.3, places=5)
            if pilot_override:
                takeover_time_us = node.get_clock().now().nanoseconds // 1000
                status.nav_state = status.NAVIGATION_STATE_ALTCTL
                pump(0.3)
                count = len(setpoints)
                pump(0.3)
                self.assertEqual(count, len(setpoints))
                self.assertTrue(phases[-1].startswith('fault'))
                # also check generation time so delayed delivery cannot hide continued output
                self.assertLess(setpoints[-1].timestamp, takeover_time_us + 100_000)
                self.assertLess(heartbeats[-1].timestamp, takeover_time_us + 100_000)
                self.assertFalse(any(m.command == m.VEHICLE_CMD_NAV_LAND for m in commands))
            else:
                if charge_advisory:
                    for warning in (1, 2, 3):
                        battery.warning = warning
                        battery.remaining = .20
                        pump(.5)
                        self.assertEqual(phases[-1], 'tracking')
                        self.assertFalse(any(m.command == m.VEHICLE_CMD_NAV_LAND for m in commands))
                if advisory:
                    battery.warning = 1
                    battery.remaining = .20
                    pump(.5)
                    self.assertFalse(any(m.command == m.VEHICLE_CMD_NAV_LAND for m in commands))
                    self.assertEqual(phases[-1], 'tracking')
                if fault == 'remaining':
                    battery.remaining = .14
                elif fault == 'battery':
                    battery.warning = 3
                elif fault == 'missing_battery':
                    send_battery = False
                elif fault == 'bounds':
                    reference.position.x = 100.0
                elif fault == 'epoch':
                    reference.frame_epoch += 1
                pump(2.5 if fault == 'missing_battery' else .5, send_command=fault != 'stale')
                self.assertTrue(any(m.command == m.VEHICLE_CMD_NAV_LAND for m in commands))
                self.assertEqual(phases[-1], 'landing')
        finally:
            os.killpg(process.pid, signal.SIGINT)
            process.wait(timeout=10)
            node.destroy_node()

    def test_sequence_and_stale_command_landing(self):
        self.run_case(False)

    def test_px4_tracking_stale_reference(self):
        self.run_case(mode='px4_tracking')

    def test_px4_tracking_pilot_override(self):
        self.run_case(pilot_override=True, mode='px4_tracking')

    def test_px4_tracking_battery_warning(self):
        self.run_case(mode='px4_tracking', fault='battery')

    def test_advisory_low_warning_still_aborts_below_minimum(self):
        self.run_case(mode='px4_tracking', fault='remaining', advisory=True)

    def test_advisory_low_warning_still_aborts_emergency(self):
        self.run_case(mode='px4_tracking', fault='battery', advisory=True)

    def test_charge_advisory_still_aborts_below_minimum(self):
        self.run_case(mode='px4_tracking', fault='remaining', charge_advisory=True)

    def test_px4_tracking_missing_battery(self):
        self.run_case(mode='px4_tracking', fault='missing_battery')

    def test_px4_tracking_invalid_bounds(self):
        self.run_case(mode='px4_tracking', fault='bounds')

    def test_px4_tracking_frame_reset(self):
        self.run_case(mode='px4_tracking', fault='epoch')

    def test_pilot_override_relinquishes(self):
        self.run_case(True)


if __name__ == '__main__':
    unittest.main()
