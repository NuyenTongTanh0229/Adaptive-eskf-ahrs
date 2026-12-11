"""BROAD sensor/reference adapter; preserves original rate and body axes."""
import numpy as np
from scipy.io import loadmat


def load(path):
    values = loadmat(path)
    n = len(values['imu_acc'])
    rate = float(values['sampling_rate'].item())
    ref = np.asarray(values['opt_quat'], dtype=float)
    valid = np.isfinite(ref).all(axis=1) & (np.linalg.norm(ref, axis=1) > 1e-8)
    return {'time': np.arange(n)/rate, 'acc': values['imu_acc']/9.81,
            'gyro': values['imu_gyr'], 'mag': values['imu_mag'], 'fresh': np.ones(n, dtype=bool),
            'ref': ref, 'valid': valid, 'movement': values['movement'].ravel().astype(bool),
            'meta': {'source': str(path), 'reference_kind': 'Optical', 'category': 'BROAD',
                     'rate_hz': rate, 'timing': 'Original BROAD sampling rate',
                     'scoring_status': 'Absolute ENU, no reference alignment'}}

