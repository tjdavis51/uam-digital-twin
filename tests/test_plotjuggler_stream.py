#!/usr/bin/env python3
"""Check plotting labels and unknown-value handling without ROS."""
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from plotjuggler_stream import odometry_packet

class PacketTest(unittest.TestCase):
    def message(self):
        return SimpleNamespace(timestamp_sample=1234567, pose_frame=1,
            POSE_FRAME_NED=1, velocity_frame=1, VELOCITY_FRAME_NED=1,
            position=[1., 2., 3.], q=[1., 0., 0., 0.],
            velocity=[0., float('nan'), 2.], reset_counter=3)

    def test_native_frame_and_timestamp(self):
        packet = odometry_packet(self.message())
        self.assertAlmostEqual(packet['timestamp'], 1.234567)
        self.assertEqual(packet['px4_ned_y'], 2.)
        self.assertEqual(packet['px4_reset_counter'], 3)
        self.assertNotIn('px4_ned_vy', packet)

    def test_does_not_mislabel_unknown_frame(self):
        msg = self.message()
        msg.pose_frame = 2
        msg.velocity_frame = 0
        packet = odometry_packet(msg)
        self.assertNotIn('px4_ned_x', packet)
        self.assertNotIn('px4_ned_vx', packet)
        self.assertEqual(packet['px4_pose_frame'], 2)

if __name__ == '__main__':
    unittest.main()
