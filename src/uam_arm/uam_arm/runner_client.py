"""Optional runner endpoint helper; no flight sequence is changed by importing it."""

import time
from uuid import uuid4
from rcl_interfaces.msg import Parameter as ParameterMessage
from rcl_interfaces.srv import GetParameters
from std_srvs.srv import Trigger
from uam_interfaces.msg import ArmStatus
from uam_interfaces.srv import SetArmPositions


class ArmClient:
    def __init__(self, node, expected_backend):
        self.expected_backend = expected_backend
        self.status = None
        self.received_at = None
        self.client = node.create_client(SetArmPositions, '/uam/arm/set_positions')
        self.stop_client = node.create_client(Trigger, '/uam/arm/stop')
        self.subscription = node.create_subscription(ArmStatus, '/uam/arm/status', self.receive, 10)

    def receive(self, message):
        self.status = message
        self.received_at = time.monotonic()

    def check_status(self):
        if self.received_at is None or time.monotonic() - self.received_at > 0.5:
            raise RuntimeError('Arm status is missing or stale')
        if self.status.backend != self.expected_backend:
            raise RuntimeError('Unexpected arm backend')
        if not self.status.feedback_valid or self.status.state == 'fault':
            raise RuntimeError(f'Arm fault: {self.status.message}')

    def request_positions(self, command_id, positions_rad, timeout_s):
        self.check_status()
        if not self.client.service_is_ready():
            raise RuntimeError('Arm service is unavailable')
        request = SetArmPositions.Request()
        request.command_id = command_id
        request.positions_rad = list(positions_rad)
        request.timeout_s = timeout_s
        # return immediately so the runner can keep its flight lease and health checks alive
        return self.client.call_async(request)

    def check_ready(self):
        self.check_status()
        if self.status.state not in ('idle', 'succeeded'):
            raise RuntimeError('Arm must be stationary before starting the sequence')

    def verify_parameters(self, node, expected, wait):
        from rclpy.parameter import Parameter

        client = node.create_client(GetParameters, '/arm/get_parameters')
        try:
            wait(client.service_is_ready, 5., 'Arm parameter service unavailable')
            request = GetParameters.Request()
            request.names = list(expected)
            future = client.call_async(request)
            wait(future.done, 5., 'Arm parameter read timed out')
            response = future.result()
            if response is None or len(response.values) != len(expected):
                raise RuntimeError('Incomplete arm parameter response')
            for name, value in zip(request.names, response.values):
                observed = Parameter.from_parameter_msg(
                    ParameterMessage(name=name, value=value)).value
                if isinstance(expected[name], list) and observed is not None:
                    observed = list(observed)
                if observed != expected[name]:
                    raise RuntimeError(f'Running arm parameter mismatch: {name}')
        finally:
            node.destroy_client(client)

    def completed(self, command_id):
        self.check_status()
        return self.status.command_id == command_id and self.status.state == 'succeeded'

    def move(self, positions_rad, timeout_s, wait):
        command_id = uuid4().hex
        future = self.request_positions(command_id, positions_rad, timeout_s)
        wait(future.done, 2., 'Arm command acceptance timed out')
        response = future.result()
        if response is None or not response.accepted:
            raise RuntimeError(f'Arm command rejected: {response.message if response else "no response"}')
        wait(lambda: self.completed(command_id), timeout_s, 'Arm did not settle')

    def stop(self):
        if self.stop_client.service_is_ready():
            return self.stop_client.call_async(Trigger.Request())
