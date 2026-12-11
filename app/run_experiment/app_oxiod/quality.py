"""Descriptive OxIOD input/reference checks; never change scoring or sensor data."""
import numpy as np


def reference_quality(gyro, ref, time, valid):
    """Report implausible adjacent optical turns, using quaternion ``wxyz``.

    The fixed warning requires an optical turn above 45 degrees while the
    trapezoidal integral of gyro angular speed is below 5 degrees. This is
    evidence of disagreement, not a declaration that either sensor is correct.
    Missing samples are not bridged and no samples are removed or altered.
    Indices and timestamps identify the left sample of each flagged pair.
    """
    gyro = np.asarray(gyro, dtype=float)
    ref = np.asarray(ref, dtype=float)
    time = np.asarray(time, dtype=float)
    valid = np.asarray(valid, dtype=bool)
    if time.ndim != 1:
        raise ValueError('time must be one-dimensional')
    n = len(time)
    if gyro.shape != (n, 3) or ref.shape != (n, 4) or valid.shape != (n,):
        raise ValueError('gyro, ref, time and valid must have matching sample counts')

    norm = np.linalg.norm(ref, axis=1)
    usable = (valid & np.isfinite(ref).all(axis=1) & (norm > 1e-8)
              & np.isfinite(gyro).all(axis=1) & np.isfinite(time))
    dt = np.diff(time)
    pairs = np.flatnonzero(usable[:-1] & usable[1:] & (dt > 0))
    q0 = ref[pairs] / norm[pairs, None]
    q1 = ref[pairs+1] / norm[pairs+1, None]
    # Quaternion sign changes describe the same rotation and must not flag.
    optical = np.rad2deg(2*np.arccos(np.clip(np.abs(np.sum(q0*q1, axis=1)), 0, 1)))
    speed = np.linalg.norm(gyro, axis=1)
    gyro_turn = np.rad2deg(.5*(speed[pairs]+speed[pairs+1])*dt[pairs])
    flagged = (optical > 45.) & (gyro_turn < 5.)
    indices = pairs[flagged]
    return {
        'method': 'Adjacent optical/gyro disagreement; descriptive only, no masking',
        'threshold_optical_turn_deg': 45.,
        'threshold_gyro_turn_deg': 5.,
        'gyro_turn_method': 'Trapezoidal integral of angular speed using adjacent timestamps',
        'index_convention': 'Zero-based left sample of adjacent pair',
        'analyzed_adjacent_pairs': int(len(pairs)),
        'flagged_adjacent_pairs': int(len(indices)),
        'max_optical_jump_deg': float(optical.max()) if len(optical) else None,
        'flagged_max_optical_jump_deg': float(optical[flagged].max()) if flagged.any() else None,
        'first20_indices': indices[:20].tolist(),
        'flagged_timestamps_s': time[indices].tolist(),
        'first20_gyro_turn_deg': gyro_turn[flagged][:20].tolist(),
    }


def magnetic_quality(mag):
    """Describe native magnetic norms without declaring clean/disturbed samples."""
    mag = np.asarray(mag, dtype=float)
    if mag.ndim != 2 or mag.shape[1] != 3:
        raise ValueError('mag must have shape (samples, 3)')
    valid = np.isfinite(mag).all(axis=1)
    norm = np.linalg.norm(mag[valid], axis=1)
    consecutive = valid[:-1] & valid[1:]
    changed = np.any(mag[1:] != mag[:-1], axis=1) & consecutive
    return {
        'method': 'Native magnetic-vector descriptive statistics; no masking',
        'samples': int(len(mag)),
        'finite_samples': int(valid.sum()),
        'zero_norm_samples': int((norm <= 1e-8).sum()),
        'norm_min': float(norm.min()) if len(norm) else None,
        'norm_median': float(np.median(norm)) if len(norm) else None,
        'norm_max': float(norm.max()) if len(norm) else None,
        'changed_adjacent_fraction': float(changed.sum()/consecutive.sum()) if consecutive.any() else None,
    }
