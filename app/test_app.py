#!/usr/bin/env python3
"""Checks for dataset routing, frame/mode handling and full-rate exports."""
import csv
import json
from pathlib import Path
import sys
import tempfile
import unittest
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'app'), str(ROOT/'app/run_experiment')]
import run
from run_compare import read_mode, build_vqf, bind_vqf
from app_oxiod.dataset import recordings, load as load_oxiod
from comparison_metrics import multiply


class ApplicationTests(unittest.TestCase):
    def test_config_spacing_comments_and_invalid_mode(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'config.conf'
            path.write_text('ekf.frame=NED # comment\nekf.DOF=6\n')
            self.assertEqual(read_mode(path), ('NED', 6))
            path.write_text('ekf.DOF=7\n')
            with self.assertRaises(ValueError): read_mode(path)

    def test_only_synchronized_oxiod_recordings(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            for name in ('walking/data1/raw/imu1.csv', 'walking/data1/syn/imu1.csv',
                         'walking/data1/syn/vi1.csv', 'walking/data2/syn/imu2.csv',
                         'walking/data2/syn/hand2.csv', 'walking/data3/syn/imu3.csv',
                         'large scale/floor1/syn/imu1.csv', 'large scale/floor1/syn/tango1.csv',
                         'large scale/floor1/syn/vi1.csv'):
                path = root/name; path.parent.mkdir(parents=True, exist_ok=True); path.touch()
            self.assertEqual([p.relative_to(root).as_posix() for p in recordings(root)],
                             ['walking/data1/syn/imu1.csv', 'walking/data2/syn/imu2.csv'])

    def test_ned_enu_transform_is_inverse_up_to_quaternion_sign(self):
        q = np.array([[.5, .5, .5, .5], [1., 0., 0., 0.]])
        basis = np.array([0., 2**-.5, 2**-.5, 0.])
        np.testing.assert_allclose(multiply(basis, multiply(basis, q)), -q, atol=1e-14)

    def test_tango_cannot_be_loaded_for_comparison(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            with self.assertRaisesRegex(ValueError, 'Tango is excluded'):
                load_oxiod(root/'large scale/floor1/syn/imu1.csv', root)

    def test_legacy_export_excludes_tango_and_requires_vicon_registration(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            row = dict(dataset='oxiod', reference_kind='Tango pose (diagnostic)', status='scored')
            (root/'summary.json').write_text(json.dumps([row]))
            run.publish(root, root/'output', ['oxiod'], 30., 1, 100)
            self.assertFalse((root/'output/oxiod').exists())
            row['reference_kind'] = 'Vicon'
            (root/'summary.json').write_text(json.dumps([row]))
            with self.assertRaisesRegex(ValueError, 'marker/IMU and time registration'):
                run.publish(root, root/'output', ['oxiod'], 30., 1, 100)

    def test_vqf_6d_ignores_magnetometer(self):
        with tempfile.TemporaryDirectory() as tmp:
            library = bind_vqf(build_vqf(Path(tmp)))
            n = 500
            gyro = np.tile([0., 0., .1], (n, 1))
            acc = np.tile([0., 0., 9.81], (n, 1))
            fresh = np.ones(n, dtype=bool)
            def estimate(dof, magnetic):
                q, bias, sigma = np.empty((n, 4)), np.empty((n, 3)), np.empty(n)
                rest, disturbed = np.empty(n, dtype=bool), np.empty(n, dtype=bool)
                library.run_vqf_mode(dof, .01, .01, n, gyro, acc,
                    np.tile(magnetic, (n, 1)), fresh, q, bias, sigma, rest, disturbed)
                return q
            np.testing.assert_array_equal(estimate(6, [1., 0., 0.]), estimate(6, [0., 1., 0.]))
            self.assertGreater(np.max(np.abs(estimate(9, [1., 0., 0.])-estimate(9, [0., 1., 0.]))), .1)

    def test_export_loss_mask_and_full_resolution(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp); cache = root/'cache'; output = root/'output'
            for sub in ('scores', 'erf', 'vqf'): (cache/sub).mkdir(parents=True)
            for sub in ('csv_results', 'visualize'): (output/sub).mkdir(parents=True)
            for algorithm in ('erf', 'vqf'):
                (cache/algorithm/'trial.csv').write_text('time_s,qw,qx,qy,qz\n0,1,0,0,0\n')
            n = 10; mask = np.arange(n) >= 3
            reference = np.tile([1., 0., 0., 0.], (n, 1))
            error = np.tile([10., 10., 0.], (n, 1)); error[:3] = 100
            np.savez(cache/'scores/trial.npz', time_s=np.arange(n), reference=reference,
                     erf=reference, vqf=reference, erf_errors_deg=error, vqf_errors_deg=2*error,
                     valid_reference_mask=np.ones(n, dtype=bool), evaluation_mask=mask)
            row = dict(trial='trial', category='test', reference_kind='Optical',
                       status='scored', scoring_status='test only')
            metrics = run.export_record((cache, output, row, 3., 2))
            self.assertEqual(metrics[0]['loss_total_deg2'], 100.)
            self.assertEqual(metrics[0]['sum_squared_total_deg2'], 700.)
            self.assertEqual(metrics[1]['loss_total_deg2'], 400.)
            with (output/'csv_results/trial/comparison_enu.csv').open() as stream:
                exported = list(csv.DictReader(stream))
            self.assertEqual(len(exported), n)  # max-points never decimates CSV/scoring
            self.assertEqual(sum(int(float(r['evaluation_mask'])) for r in exported), 7)
            self.assertTrue((output/'visualize/trial_roll_pitch_heading.png').is_file())
            self.assertTrue((output/'visualize/trial_orientation_errors.png').is_file())
            self.assertTrue(all(p.is_file() and p.suffix == '.png' for p in (output/'visualize').iterdir()))
            row.update(dataset='oxiod', reference_kind='Vicon', samples=n, scoring_samples=int(mask.sum()),
                       erf={key: metrics[0][key] for key in run.METRICS},
                       vqf={key: metrics[1][key] for key in run.METRICS},
                       alignment=dict(alignment_method='Vicon prefix gyro mounting + validated constant time offset',
                                      marker_from_imu_xyzw=[0., 0., 0., 1.],
                                      reference_time_offset_s=.23, time_offset_accepted=True))
            # publish expects the per-dataset cache beneath the run root.
            cache.rename(root/'oxiod')
            (root/'summary.json').write_text(json.dumps([row]))
            (root/'fusion.conf').write_text('ekf.frame = ENU\n')
            published = root/'published'
            published.mkdir()
            run.publish(root, published, ['oxiod'], 3., 1, 100)
            with (published/'oxiod/csv_results/reference_alignment.csv').open() as stream:
                alignment = list(csv.DictReader(stream))
            self.assertEqual(len(alignment), 1)
            self.assertEqual(json.loads(alignment[0]['marker_from_imu_xyzw']), [0., 0., 0., 1.])
            self.assertEqual(float(alignment[0]['reference_time_offset_s']), .23)


if __name__ == '__main__': unittest.main()
