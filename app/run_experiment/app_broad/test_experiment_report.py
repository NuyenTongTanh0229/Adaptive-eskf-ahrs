"""Check wrapped Euler scoring, reference masking and final CSV averages."""
from pathlib import Path
import csv
import sys
import tempfile
import unittest
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'common'))
from experiment_report import angle_metrics, write_table, METRIC_KEYS


def yaw(degrees):
    radians = np.deg2rad(np.asarray(degrees))/2
    return np.column_stack((np.cos(radians), np.zeros_like(radians),
                            np.zeros_like(radians), np.sin(radians)))


class ReportTests(unittest.TestCase):
    def test_wrap_normalization_and_reference_mask(self):
        estimate = yaw([179, 20])*2
        reference = yaw([-179, 0])
        reference[1] = np.nan
        values = angle_metrics(estimate, reference, np.array([True, False]))
        self.assertAlmostEqual(values['yaw_rmse_deg'], 2)
        self.assertAlmostEqual(values['roll_rmse_deg'], 0)
        self.assertAlmostEqual(values['pitch_rmse_deg'], 0)
        with self.assertRaises(ValueError):
            angle_metrics(estimate, reference, np.zeros(2, dtype=bool))

    def test_mean_is_per_trial_and_last(self):
        rows = []
        for name, count, value in [('short', 10, 1.), ('long', 1000, 3.)]:
            row = dict(trial=name, samples=count, evaluation_samples={'post_warmup': count})
            for algorithm, multiplier in [('erf', 1), ('vqf', 2)]:
                row[algorithm] = {phase: {key: value*multiplier for key in METRIC_KEYS}
                                  for phase in ('all_movement', 'post_warmup')}
            rows.append(row)
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory)
            write_table(output, rows)
            for name in ('angle_errors.csv', 'summary.csv'):
                with (output/name).open() as stream:
                    records = list(csv.DictReader(stream))
                self.assertEqual(len(records), 3)
                self.assertEqual(records[-1]['trial'], 'MEAN')
                key = 'erf_roll_rmse_deg' if name.startswith('angle') else 'erf_post_warmup_roll_rmse_deg'
                self.assertEqual(float(records[-1][key]), 2.)
                self.assertEqual(float(records[-1][key.replace('erf_', 'vqf_')]), 4.)


if __name__ == '__main__':
    unittest.main()
