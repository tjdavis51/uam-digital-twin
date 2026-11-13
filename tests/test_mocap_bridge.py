#!/usr/bin/env python3
"""Small conversion and timestamp checks that also work without ROS."""
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from mocap_bridge import convert, rotate, SampleGate, fill_odometry, disarmed_status_fresh, PublicationGate


class BridgeTest(unittest.TestCase):
    def assertVector(self, actual, expected):
        for a, b in zip(actual, expected):
            self.assertAlmostEqual(a, b)

    def test_axes_and_level_body(self):
        p, q = convert((1, 2, 3), (1, 0, 0, 0), (0, 0, 0), (0, 1, 0, 0), (0, 0, 0))
        self.assertVector(p, (1, -2, -3))
        self.assertVector(rotate(q, (1, 2, 3)), (1, 2, 3))

    def test_yaw_and_rotating_marker_offset(self):
        yaw = (2**-0.5, 0, 0, 2**-0.5)
        p, q = convert((3, 4, 5), yaw, (3, 4, 5), (0, 1, 0, 0), (1, 0, 0))
        self.assertVector(p, (0, -1, 0))
        self.assertVector(rotate(q, (1, 0, 0)), (0, -1, 0))

    def test_invalid_pose(self):
        for p, q in [((float('nan'), 0, 0), (1, 0, 0, 0)), ((0, 0, 0), (0, 0, 0, 0))]:
            with self.assertRaises(ValueError):
                convert(p, q, (0, 0, 0), (1, 0, 0, 0), (0, 0, 0))

    def test_timestamps(self):
        gate = SampleGate(0.25)
        gate.check(1_000_000_000, 1_010_000_000)
        gate.last_stamp = 1_000_000_000
        for stamp, now in [(0, 1), (1_000_000_000, 1_010_000_000),
                           (900_000_000, 1_010_000_000), (2_000_000_000, 2_300_000_000),
                           (3_000_000_000, 2_000_000_000)]:
            with self.assertRaises(ValueError):
                gate.check(stamp, now)

    def test_bench_requires_recent_disarmed_status(self):
        status = SimpleNamespace(timestamp=10_000_000, arming_state=1)
        self.assertTrue(disarmed_status_fresh(status, 20, 20.1, 10.1, 1))
        self.assertFalse(disarmed_status_fresh(None, None, 20.1, 10.1, 1))
        self.assertFalse(disarmed_status_fresh(status, 20, 22, 10.1, 1))
        self.assertFalse(disarmed_status_fresh(status, 20, 20.1, 12, 1))
        self.assertFalse(disarmed_status_fresh(status, 20, 20.1, 8, 1))
        status.arming_state = 2
        self.assertFalse(disarmed_status_fresh(status, 20, 20.1, 10.1, 1))

    def test_rc_aiding_survives_arming_but_requires_ground_start(self):
        gate = PublicationGate(rc_flight=True)
        self.assertFalse(gate.allows(False))
        self.assertTrue(gate.allows(True))
        self.assertTrue(gate.allows(False))
        self.assertTrue(gate.allows(False))
        # a new process must not silently start publishing in midair
        self.assertFalse(PublicationGate(rc_flight=True).allows(False))
        bench = PublicationGate(bench=True)
        self.assertTrue(bench.allows(True))
        self.assertFalse(bench.allows(False))

    def test_message_unknown_fields(self):
        import math
        msg = SimpleNamespace(POSE_FRAME_FRD=2, VELOCITY_FRAME_UNKNOWN=0)
        fill_odometry(msg, (1, -2, -3), (1, 0, 0, 0), 1_000_000_000, 1_010_000_000)
        self.assertEqual(msg.timestamp_sample, 1_000_000)
        self.assertEqual(msg.timestamp, 1_010_000)
        self.assertEqual(msg.pose_frame, 2)
        self.assertTrue(all(math.isnan(x) for x in msg.velocity))
        self.assertTrue(all(math.isnan(x) for x in msg.position_variance))
        self.assertEqual(msg.quality, -1)


if __name__ == '__main__':
    unittest.main()
