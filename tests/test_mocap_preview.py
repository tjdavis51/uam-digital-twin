#!/usr/bin/env python3
"""Check preview transforms without needing ROS or an aircraft."""
import importlib.util
from pathlib import Path
import unittest

spec = importlib.util.spec_from_file_location('preview', Path(__file__).resolve().parents[1] / 'scripts/mocap_preview.py')
preview = importlib.util.module_from_spec(spec)
spec.loader.exec_module(preview)


class TransformTest(unittest.TestCase):
    rotation = (2**-0.5, 2**-0.5, 0, 0)

    def assert_vector(self, actual, expected):
        for a, b in zip(actual, expected):
            self.assertAlmostEqual(a, b)

    def test_identity_for_confirmed_z_up(self):
        p, q = preview.convert_pose((1, 2, 3), (1, 0, 0, 0), (1, 0, 0, 0))
        self.assert_vector(p, (1, 2, 3))
        self.assert_vector(q, (1, 0, 0, 0))

    def test_y_up_and_horizontal_axes(self):
        for source, target in [((1, 0, 0), (1, 0, 0)), ((0, 1, 0), (0, 0, 1)), ((0, 0, 1), (0, -1, 0))]:
            p, _ = preview.convert_pose(source, (1, 0, 0, 0), self.rotation)
            self.assert_vector(p, target)

    def test_orientation_world_rotation_and_inverse(self):
        p, q = preview.convert_pose((2, 3, 4), (1, 0, 0, 0), self.rotation)
        self.assert_vector(q, self.rotation)
        inverse = (self.rotation[0], -self.rotation[1], 0, 0)
        restored, orientation = preview.convert_pose(p, q, inverse)
        self.assert_vector(restored, (2, 3, 4))
        self.assert_vector(orientation, (1, 0, 0, 0))

    def test_reject_invalid_measurements(self):
        with self.assertRaises(ValueError):
            preview.convert_pose((float('nan'), 0, 0), (1, 0, 0, 0), self.rotation)
        with self.assertRaises(ValueError):
            preview.convert_pose((0, 0, 0), (0, 0, 0, 0), self.rotation)


if __name__ == '__main__':
    unittest.main()
