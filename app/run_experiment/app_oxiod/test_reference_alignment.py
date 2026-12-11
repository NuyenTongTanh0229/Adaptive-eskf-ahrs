"""Synthetic registration checks; run directly with Python/NumPy/SciPy."""
from pathlib import Path
import sys
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
sys.path.insert(0, str(Path(__file__).resolve().parent))
from dataset import mount_reference


class TangoRegistration(unittest.TestCase):
    def data(self):
        time = np.arange(6000)/100
        imu = Rotation.from_euler('xyz', np.column_stack((
            .5*np.sin(time), .4*np.cos(.7*time), .8*np.sin(.4*time))))
        mount = Rotation.from_euler('xyz', [1.2, -.7, .3])
        reference = imu*mount.inv()
        return {'time': time, 'ref': reference.as_quat()[:, [3, 0, 1, 2]],
                'valid': np.ones(len(time), bool),
                'registration_gravity': imu.inv().apply([0, 0, 1]),
                'gyro': np.zeros((len(time), 3)),
                'meta': {'reference_kind': 'Tango pose (diagnostic)'}}, imu, mount

    def test_recovers_known_mount_despite_unusable_gyro(self):
        data, truth, mount = self.data()
        corrected, info = mount_reference(data)
        recovered = Rotation.from_quat(info['marker_from_imu_xyzw'])
        self.assertLess((mount.inv()*recovered).magnitude(), 1e-7)
        self.assertLess(np.max((truth.inv()*Rotation.from_quat(corrected[:, [1, 2, 3, 0]])).magnitude()), 1e-7)

    def test_scoring_samples_never_enter_fit(self):
        data, _, _ = self.data(); _, before = mount_reference(data)
        data['ref'][3000:] = [1, 0, 0, 0]
        data['registration_gravity'][3000:] = [1, 0, 0]
        data['gyro'][:] = 100
        _, after = mount_reference(data)
        np.testing.assert_array_equal(before['marker_from_imu_xyzw'], after['marker_from_imu_xyzw'])

    def test_invalid_reference_is_preserved(self):
        data, _, _ = self.data(); data['valid'][100:150] = False
        data['ref'][100:150] = np.nan
        corrected, _ = mount_reference(data)
        self.assertTrue(np.isnan(corrected[100:150]).all())
        self.assertTrue(np.isfinite(corrected[data['valid']]).all())

    def test_unobservable_registration_is_rejected(self):
        data, _, _ = self.data(); data['registration_gravity'][:] = [0, 0, 1]
        with self.assertRaisesRegex(ValueError, 'unobservable'):
            mount_reference(data)


class ViconRegistration(unittest.TestCase):
    def data(self, lag=.23):
        time = np.arange(6000)/100
        def orientation(t):
            return Rotation.from_euler('xyz', np.column_stack((
                .5*np.sin(1.3*t), .4*np.cos(.7*t), .8*np.sin(.4*t))))
        mount = Rotation.from_euler('xyz', [1.2, -.7, .3])
        pose = orientation(time+lag)*mount.inv()
        eps = 1e-4
        gyro = (orientation(time-eps).inv()*orientation(time+eps)).as_rotvec()/(2*eps)
        return {'time': time, 'ref': pose.as_quat()[:, [3, 0, 1, 2]],
                'valid': np.ones(len(time), bool), 'gyro': gyro,
                'meta': {'reference_kind': 'Vicon'}}, orientation(time), mount

    def test_recovers_mount_and_both_time_offset_signs(self):
        for lag in (.23, -.18):
            data, truth, mount = self.data(lag)
            corrected, info = mount_reference(data)
            self.assertTrue(info['time_offset_accepted'])
            self.assertAlmostEqual(info['reference_time_offset_s'], lag, delta=.002)
            recovered = Rotation.from_quat(info['marker_from_imu_xyzw'])
            self.assertLess((mount.inv()*recovered).magnitude(), .002)
            valid = np.isfinite(corrected).all(axis=1)
            error = (truth[valid].inv()*Rotation.from_quat(corrected[valid][:, [1, 2, 3, 0]])).magnitude()
            self.assertLess(np.max(error), .003)
            self.assertTrue(np.isnan(corrected[~valid]).all())
            self.assertTrue((~valid).any())  # unsupported shifted tail/prefix excluded

    def test_no_spurious_time_offset(self):
        data, _, _ = self.data(0)
        _, info = mount_reference(data)
        self.assertFalse(info['time_offset_accepted'])
        self.assertEqual(info['reference_time_offset_s'], 0.)

    def test_evaluation_never_changes_registration(self):
        data, _, _ = self.data()
        _, before = mount_reference(data)
        data['ref'][3000:] = [1, 0, 0, 0]
        data['gyro'][3000:] = 100
        _, after = mount_reference(data)
        self.assertEqual(before, after)

    def test_shift_does_not_bridge_reference_gap(self):
        data, _, _ = self.data(.23)
        data['valid'][4000:4020] = False
        data['ref'][4000:4020] = np.nan
        corrected, info = mount_reference(data)
        query = data['time']-info['reference_time_offset_s']
        inside_gap = (query > 40.) & (query < 40.19)
        self.assertTrue(inside_gap.any())
        self.assertTrue(np.isnan(corrected[inside_gap]).all())

    def test_static_prefix_is_not_fitted(self):
        data, _, _ = self.data()
        data['ref'][:3000] = [1, 0, 0, 0]
        with self.assertRaisesRegex(ValueError, 'insufficient'):
            mount_reference(data)


if __name__ == '__main__':
    unittest.main()
