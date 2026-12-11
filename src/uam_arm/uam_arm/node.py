"""ROS endpoints for the arm, launched separately from flight control."""

import time
from math import isfinite

import rclpy
from rclpy.node import Node
from rcl_interfaces.msg import ParameterDescriptor
from std_srvs.srv import Trigger
from uam_interfaces.msg import ArmStatus
from uam_interfaces.srv import SetArmPositions

from uam_arm.controller import ArmController
from uam_arm.driver import MockArmDriver, Ax12aDriver


class ArmNode(Node):
    def __init__(self):
        super().__init__('arm')

        # keep startup configuration fixed so ROS parameters cannot disagree with the driver
        def parameter(name, default):
            return self.declare_parameter(
                name, default, ParameterDescriptor(read_only=True)).value

        self.backend = parameter('backend', 'mock')
        minimum = parameter('minimum_positions_rad', [-0.5] * 3)
        maximum = parameter('maximum_positions_rad', [0.5] * 3)
        initial = parameter('initial_positions_rad', [0.0] * 3)
        speed = parameter('maximum_speed_rad_s', 0.2)
        tolerance = parameter('position_tolerance_rad', 0.02)
        settling = parameter('settling_time_s', 0.3)
        rate = parameter('update_rate_hz', 20.0)
        ids = parameter('servo_ids', [7, 16, 19])
        baud = parameter('baud_rate', 1000000)
        device = parameter('device', '')
        zero_ticks = parameter('zero_ticks', [512] * 3)
        directions = parameter('directions', [1] * 3)
        if not isfinite(rate) or rate < 1 or rate > 100:
            raise ValueError('Update rate must be between 1 and 100 Hz')
        if self.backend == 'mock':
            self.driver = MockArmDriver(initial, speed)
        elif self.backend == 'ax12a':
            self.driver = Ax12aDriver(device, ids, baud, minimum, maximum, speed, zero_ticks, directions)
        else:
            raise ValueError('Backend must be mock or ax12a')
        try:
            self.controller = ArmController(self.driver, minimum, maximum, tolerance, settling)
        except ValueError:
            self.driver.close()
            raise

        self.publisher = self.create_publisher(ArmStatus, '/uam/arm/status', 10)
        self.service = self.create_service(SetArmPositions, '/uam/arm/set_positions', self.set_positions)
        self.stop_service = self.create_service(Trigger, '/uam/arm/stop', self.stop)
        self.timer = self.create_timer(1.0 / rate, self.tick)
        self.get_logger().info(f'Arm backend: {self.backend}; no startup movement requested')

    def set_positions(self, request, response):
        # acceptance is not completion, the runner must monitor the matching command id
        response.accepted, response.message = self.controller.request(
            request.command_id, list(request.positions_rad), request.timeout_s, time.monotonic())
        return response

    def tick(self):
        self.controller.update(time.monotonic())
        status = ArmStatus()
        status.header.stamp = self.get_clock().now().to_msg()
        status.backend = self.backend
        status.command_id = self.controller.command_id
        status.state = self.controller.state
        status.message = self.controller.message
        status.feedback_valid = self.controller.feedback_valid
        status.positions_rad = self.controller.positions
        status.target_positions_rad = self.controller.target
        self.publisher.publish(status)

    def stop(self, request, response):
        self.controller.stop('Stop requested; inspect arm before restarting')
        response.success = True
        response.message = 'Arm fault latched; requested hold at measured position'
        return response

    def destroy_node(self):
        self.driver.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = ArmNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
