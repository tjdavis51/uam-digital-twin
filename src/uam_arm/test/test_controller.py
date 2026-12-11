import unittest
import sys
from types import SimpleNamespace
from unittest.mock import Mock, patch

from uam_arm.controller import ArmController
from uam_arm.driver import MockArmDriver, Ax12aDriver


class ArmTests(unittest.TestCase):
    def setUp(self):
        self.driver = MockArmDriver([0.0] * 3, 0.2)
        self.controller = ArmController(self.driver, [-0.5] * 3, [0.5] * 3)
        self.controller.update(0.0)

    def test_completion_requires_feedback_and_settling(self):
        arm = self.controller
        self.assertTrue(arm.request('one', [0.2, 0.0, -0.2], 5.0, 0.0)[0])
        arm.update(0.1)
        self.assertEqual(arm.state, 'moving')
        arm.update(1.0)
        self.assertEqual(arm.state, 'moving')
        arm.update(1.4)
        self.assertEqual(arm.state, 'succeeded')
        self.assertEqual(arm.positions, [0.2, 0.0, -0.2])
        self.assertFalse(arm.request('one', [0.0] * 3, 5.0, 1.4)[0])

    def test_invalid_requests_do_not_change_goal(self):
        for goal in ([0.6, 0, 0], [float('nan'), 0, 0], [0, 0]):
            self.assertFalse(self.controller.request('bad', goal, 5, 0)[0])
        self.assertFalse(self.controller.request('bad', [0] * 3, float('inf'), 0)[0])
        self.assertEqual(self.driver.target, [0.0] * 3)

    def test_busy_and_stale_rejection(self):
        self.assertFalse(self.controller.request('late', [0.1] * 3, 5, 1)[0])
        self.assertTrue(self.controller.request('first', [0.1] * 3, 5, 0)[0])
        self.assertFalse(self.controller.request('second', [0.2] * 3, 5, 0)[0])

    def test_timeout_latches_and_holds_measured_position(self):
        arm = self.controller
        arm.request('slow', [0.5] * 3, 0.4, 0)
        arm.update(0.5)
        self.assertEqual(arm.state, 'fault')
        self.assertEqual(self.driver.target, self.driver.positions)
        arm.update(4)
        self.assertEqual(arm.state, 'fault')
        self.assertFalse(arm.request('retry', [0] * 3, 5, 4)[0])

    def test_feedback_failure(self):
        self.driver.read_positions = lambda: [float('nan')] * 3
        self.controller.update(0.1)
        self.assertFalse(self.controller.feedback_valid)
        self.assertEqual(self.controller.state, 'fault')

    def test_full_sweep_in_software(self):
        driver = MockArmDriver([0.]*3, .3)
        controller = ArmController(driver, [-1.5662]*3, [1.56]*3)
        now = 0.
        controller.update(now)
        for index, positions in enumerate(([1.56]*3, [1.56, 1.56, -1.5662], [0.]*3)):
            self.assertTrue(controller.request(str(index), positions, 22., now)[0])
            while controller.state == 'moving':
                now += .05
                controller.update(now)
            self.assertEqual(controller.state, 'succeeded')
            self.assertEqual(controller.positions, positions)

    def test_hardware_preloads_position_before_enabling_torque(self):
        port = Mock(is_open=True)
        packet = Mock()
        packet.ping.return_value = (12, 0, 0)
        packet.read2ByteTxRx.side_effect = lambda port, servo, address: ({6: 0, 8: 1023, 36: 512}[address], 0, 0)
        packet.write1ByteTxRx.return_value = (0, 0)
        packet.write2ByteTxRx.return_value = (0, 0)
        sdk = SimpleNamespace(PortHandler=Mock(return_value=port),
                              PacketHandler=Mock(return_value=packet), COMM_SUCCESS=0)
        with patch.dict(sys.modules, dynamixel_sdk=sdk):
            driver = Ax12aDriver('/dev/example', [7, 16, 19], 1000000,
                                 [-1.5662]*3, [1.56]*3, .3, [512]*3, [1]*3)
        packet.write2ByteTxRx.assert_not_called()
        packet.write1ByteTxRx.assert_not_called()
        self.assertEqual(driver.read_positions(), [0.]*3)
        with self.assertRaises(ValueError):
            driver.set_joint_positions([1.57]*3)
        packet.write2ByteTxRx.assert_not_called()
        driver.set_joint_positions([1.56]*3)
        writes = [(call, args[1:]) for call, args, _ in packet.mock_calls if call.startswith('write')]
        self.assertEqual(writes[:2], [('write2ByteTxRx', (7, 32, 25)),
                                     ('write2ByteTxRx', (7, 30, 512))])
        self.assertEqual(writes[6], ('write1ByteTxRx', (7, 24, 1)))
        self.assertEqual(writes[9], ('write2ByteTxRx', (7, 30, 817)))
        self.assertEqual(driver.goal_ticks([1.56, 1.56, -1.5662]), [817, 817, 206])
        driver.close()
        port.closePort.assert_called_once()


if __name__ == '__main__':
    unittest.main()
