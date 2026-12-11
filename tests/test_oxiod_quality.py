"""OxIOD quality warnings report disagreements without modifying data."""
import importlib.util
import json
from pathlib import Path
import unittest

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location(
    'oxiod_quality', ROOT/'app/run_experiment/app_oxiod/quality.py')
quality = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(quality)


def yaw_quaternion(degrees):
    angle = np.deg2rad(degrees)/2
    return np.column_stack((np.cos(angle), np.zeros(len(angle)),
                            np.zeros(len(angle)), np.sin(angle)))


class OxiodQuality(unittest.TestCase):
    def test_real_high_turn_is_not_flagged(self):
        time = np.arange(3)*.01
        ref = yaw_quaternion([0, 90, 180])
        gyro = np.tile([0., 0., np.deg2rad(90)/.01], (3, 1))
        result = quality.reference_quality(gyro, ref, time, np.ones(3, dtype=bool))
        self.assertEqual(result['analyzed_adjacent_pairs'], 2)
        self.assertEqual(result['flagged_adjacent_pairs'], 0)
        self.assertAlmostEqual(result['max_optical_jump_deg'], 90.)

    def test_impossible_reference_jump_is_reported_without_mutation(self):
        time = np.arange(4)*.01
        ref = yaw_quaternion([0, 0, 120, 120])
        gyro = np.zeros((4, 3))
        valid = np.ones(4, dtype=bool)
        original = [x.copy() for x in [gyro, ref, time, valid]]
        result = quality.reference_quality(gyro, ref, time, valid)
        self.assertEqual(result['flagged_adjacent_pairs'], 1)
        self.assertEqual(result['first20_indices'], [1])
        self.assertEqual(result['flagged_timestamps_s'], [.01])
        self.assertAlmostEqual(result['flagged_max_optical_jump_deg'], 120.)
        for actual, expected in zip([gyro, ref, time, valid], original):
            np.testing.assert_array_equal(actual, expected)
        json.dumps(result, allow_nan=False)

    def test_nan_gap_and_invalid_sample_are_not_bridged(self):
        ref = yaw_quaternion([0, 0, 120, 120, 120])
        ref[1] = np.nan
        valid = np.ones(5, dtype=bool)
        valid[3] = False
        result = quality.reference_quality(np.zeros((5, 3)), ref, np.arange(5)*.01, valid)
        self.assertEqual(result['analyzed_adjacent_pairs'], 0)
        self.assertEqual(result['flagged_adjacent_pairs'], 0)
        self.assertIsNone(result['max_optical_jump_deg'])
        json.dumps(result, allow_nan=False)

    def test_quaternion_sign_flip_is_not_an_optical_jump(self):
        ref = yaw_quaternion([20, 20])
        ref[1] *= -1
        result = quality.reference_quality(np.zeros((2, 3)), ref, np.array([0., .01]), np.ones(2, dtype=bool))
        self.assertEqual(result['flagged_adjacent_pairs'], 0)
        self.assertLess(result['max_optical_jump_deg'], 1e-5)

    def test_actual_sample_interval_controls_gyro_turn(self):
        # A 90-degree change over a full second agrees with this gyro speed.
        result = quality.reference_quality(
            np.tile([0., 0., np.pi/2], (2, 1)), yaw_quaternion([0, 90]),
            np.array([0., 1.]), np.ones(2, dtype=bool))
        self.assertEqual(result['flagged_adjacent_pairs'], 0)

    def test_magnetic_norms_are_descriptive_and_serializable(self):
        mag = np.array([[3., 4., 0.], [3., 4., 0.], [0., 0., 0.], [np.nan, 0., 0.]])
        result = quality.magnetic_quality(mag)
        self.assertEqual(result['finite_samples'], 3)
        self.assertEqual(result['zero_norm_samples'], 1)
        self.assertEqual(result['norm_min'], 0.)
        self.assertEqual(result['norm_max'], 5.)
        self.assertEqual(result['changed_adjacent_fraction'], .5)
        json.dumps(result, allow_nan=False)


if __name__ == '__main__':
    unittest.main()
