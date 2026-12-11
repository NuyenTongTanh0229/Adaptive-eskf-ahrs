"""OxIOD input conversion. Reference poses are never supplied to a filter."""
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

RATE = 100.0


def phone_channels(values):
    if values.shape[1] == 10:  # Android synchronized export: acc, gyro, mag.
        return values[:, 1:4] / 9.81, values[:, 4:7], values[:, 7:10]
    # CoreMotion gravity points down. Convert total acceleration to the
    # specific-force convention used by ERF/VQF; retain the original body axes.
    return -(values[:, 7:10] + values[:, 10:13]), values[:, 4:7], values[:, 13:16]


def recordings(root):
    """Only synchronized recordings with an independent Vicon pose pair."""
    root = Path(root)
    return [path for path in sorted(root.glob('**/syn/imu*.csv'))
            if path.relative_to(root).parts[0] != 'large scale'
            and vicon_reference(path) is not None]


def vicon_reference(path):
    path = Path(path)
    number = path.stem[3:]
    return next((path.parent/f'{prefix}{number}.csv' for prefix in ('vi', 'hand')
                 if (path.parent/f'{prefix}{number}.csv').is_file()), None)


def load(path, root):
    path, root = Path(path), Path(root)
    relative = path.relative_to(root)
    if relative.parts[0] == 'large scale':
        raise ValueError('OxIOD comparison requires Vicon ground truth; Tango is excluded')
    ref_path = vicon_reference(path)
    if ref_path is None:
        raise ValueError('missing synchronized Vicon reference')
    imu = np.loadtxt(path, delimiter=',', ndmin=2)
    poses = np.loadtxt(ref_path, delimiter=',', ndmin=2)
    if len(imu) != len(poses):
        raise ValueError('synchronized IMU/Vicon row count mismatch')
    # Exported epoch timestamps have lost precision. Use supplied synchronized
    # row pairs on the 100 Hz grid, then register the residual constant lag.
    time = np.arange(len(imu))/RATE
    acc, gyro, mag = phone_channels(imu)
    ref = poses[:, [8, 5, 6, 7]]
    valid = np.isfinite(ref).all(axis=1) & (np.linalg.norm(ref, axis=1) > 1e-8)
    meta = {'source': str(path), 'category': relative.parts[0],
            'reference_kind': 'Vicon', 'rate_hz': RATE,
            'reference_source': str(ref_path), 'source_samples': len(imu),
            'timing': 'Synchronized row index at 100 Hz; residual constant lag registered on prefix',
            'scoring_status': 'Vicon, marker/IMU mount, time offset and heading registered on prefix only'}
    if not all(np.isfinite(a).all() for a in (acc, gyro, mag)) or np.any(np.linalg.norm(acc, axis=1) < 1e-8):
        raise ValueError('invalid sensor vectors; no silent sensor imputation')
    fresh = np.r_[True, np.any(np.diff(mag, axis=0) != 0, axis=1)]
    fresh &= np.linalg.norm(mag, axis=1) > 1e-8
    result = {'time': time, 'acc': acc, 'gyro': gyro, 'mag': mag, 'fresh': fresh,
              'ref': ref, 'valid': valid, 'meta': meta}
    return result


def _mount_tango_reference(data, rotation, valid, calibration_seconds):
    """Prefix-only gravity registration for unverified Tango pairs.

    Their gyro/pose time correspondence is not established. Fitting a full
    mount from those angular velocities can introduce arbitrary 100+ degree
    tilt errors. Register gravity instead, and retain diagnostic-only status:
    phone gravity is an estimate, and this does not certify timing or yaw.
    """
    if 'registration_gravity' not in data:
        raise ValueError('Tango registration requires the phone-reported gravity channel')
    gravity = np.asarray(data['registration_gravity'], dtype=float)
    length = np.linalg.norm(gravity, axis=1)
    mask = valid & (data['time'] < calibration_seconds)
    mask &= np.isfinite(gravity).all(axis=1) & (length > 1e-8)
    if mask.sum() < 20:
        raise ValueError('insufficient prefix gravity for Tango frame registration')
    source = gravity[mask]/length[mask, None]
    target = rotation[mask].inv().apply([0, 0, 1])
    singular = np.linalg.svd(source, compute_uv=False)
    if singular[1] < 1e-4:
        raise ValueError('Tango gravity registration is unobservable')
    weights = np.ones(len(source))
    for _ in range(5):
        mount, _ = Rotation.align_vectors(target, source, weights=weights)
        residual = np.linalg.norm(target-mount.apply(source), axis=1)
        scale = max(.02, 2*np.median(residual))
        weights = np.minimum(1, scale/np.maximum(residual, 1e-12))
    angle = np.rad2deg(np.arccos(np.clip(np.sum(target*mount.apply(source), axis=1), -1, 1)))
    corrected = (rotation*mount).as_quat()[:, [3, 0, 1, 2]]
    corrected[~valid] = np.nan
    return corrected, {
        'calibration_seconds': calibration_seconds, 'fit_samples': int(mask.sum()),
        'marker_from_imu_xyzw': mount.as_quat().tolist(),
        'alignment_method': 'Tango prefix gravity registration (diagnostic only)',
        'gravity_singular_values': singular.tolist(),
        'gravity_residual_median_deg': float(np.median(angle)),
        'gravity_residual_rmse_deg': float(np.sqrt(np.mean(angle**2))),
        'gravity_residual_p95_deg': float(np.percentile(angle, 95)),
        'reference_quality': 'Unverified timing/yaw; phone gravity is itself an estimate, not independent ground truth',
    }


def mount_reference(data, calibration_seconds=30.):
    """Register Vicon with prefix gyro/timing, or diagnostic Tango with prefix gravity.

    This postprocessing applies one identical mount to the reference for both
    algorithms. Evaluation samples never enter the fit.
    """
    ref = data['ref'].copy()
    valid = data['valid']
    ref[valid] /= np.linalg.norm(ref[valid], axis=1)[:, None]
    safe = ref.copy()
    safe[~valid] = [1, 0, 0, 0]
    rotation = Rotation.from_quat(safe[:, [1, 2, 3, 0]])
    if data.get('meta', {}).get('reference_kind') == 'Tango pose (diagnostic)':
        return _mount_tango_reference(data, rotation, valid, calibration_seconds)
    return _mount_vicon_reference(data, rotation, valid, calibration_seconds)


def _fit_gyro_mount(target, source):
    singular = np.linalg.svd(source, compute_uv=False)
    if len(source) < 20 or singular[1] < 1e-4:
        raise ValueError('insufficient observable prefix rotation for Vicon registration')
    weights = np.ones(len(source))
    for _ in range(5):
        mount, _ = Rotation.align_vectors(target, source, weights=weights)
        residual = np.linalg.norm(target-mount.apply(source), axis=1)
        scale = max(.01, 2*np.median(residual))
        weights = np.minimum(1, scale/np.maximum(residual, 1e-12))
    return mount


def _mount_vicon_reference(data, rotation, valid, calibration_seconds):
    """Estimate constant mounting and clock offset using the prefix alone.

    Positive lag means gyro(t+lag) matches pose angular velocity(t), hence
    reference at IMU time t is pose(t-lag). Accept lag only if held-out prefix
    blocks improve, never by ERF/VQF accuracy on evaluation samples.
    """
    time = np.asarray(data['time'])
    stride = 5
    dt = time[stride:]-time[:-stride]
    midpoint = (time[stride:]+time[:-stride])/2
    omega = (rotation[:-stride].inv()*rotation[stride:]).as_rotvec()/dt[:, None]
    # Trapezoidal gyro averages match the finite-difference pose window.
    gyro = np.asarray(data['gyro'])
    integral = np.vstack((np.zeros(3), np.cumsum((gyro[1:]+gyro[:-1])/2*np.diff(time)[:, None], axis=0)))
    averaged = (integral[stride:]-integral[:-stride])/dt[:, None]
    # One common support for every candidate prevents edge/sample-count bias.
    mask = np.convolve(valid.astype(int), np.ones(stride+1, dtype=int), mode='valid') == stride+1
    mask &= (time[:-stride] >= .55) & (time[stride:] < calibration_seconds-.55)
    mask &= (np.linalg.norm(omega, axis=1) > .03) & (np.linalg.norm(omega, axis=1) < 10)
    target, stamps = omega[mask], midpoint[mask]
    if len(stamps) < 60:
        raise ValueError('insufficient prefix rotation for Vicon timing/mount registration')
    train = (np.floor(stamps).astype(int) % 3) != 2
    test = ~train
    if min(train.sum(), test.sum()) < 20:
        raise ValueError('insufficient held-out prefix rotation for Vicon registration')

    def candidate(lag):
        shifted = stamps+lag
        source = np.column_stack([np.interp(shifted, midpoint, averaged[:, i]) for i in range(3)])
        mount = _fit_gyro_mount(target[train], source[train])
        residual = np.linalg.norm(target-mount.apply(source), axis=1)
        # Trim only the largest 10% so occasional optical outliers do not
        # determine timing. The identical mask is used for all lag candidates.
        def score(values):
            return float(np.sqrt(np.mean(np.sort(values)[:max(1, int(.9*len(values)))]**2)))
        return score(residual[train]), score(residual[test]), source

    baseline = candidate(0.)
    candidates = [(lag, candidate(lag)) for lag in np.arange(-.5, .5001, .01)]
    lag, best = min(candidates, key=lambda item: item[1][0])
    refined = [(value, candidate(value)) for value in np.arange(max(-.5, lag-.009), min(.5, lag+.009)+.0001, .001)]
    lag, best = min(refined, key=lambda item: item[1][0])
    accepted = (abs(lag) >= .005 and abs(lag) < .49 and
                best[0] < .8*baseline[0] and best[1] < .8*baseline[1] and
                baseline[1]-best[1] > .005)
    fitted_lag = float(lag)
    if not accepted:
        lag, best = 0., baseline
    mount = _fit_gyro_mount(target, best[2])
    residual = np.linalg.norm(target-mount.apply(best[2]), axis=1)
    corrected = (rotation*mount).as_quat()[:, [3, 0, 1, 2]]
    corrected[~valid] = np.nan
    if lag:
        # Interpolate poses, never estimator outputs. Do not extrapolate or
        # bridge gaps in the original reference validity mask.
        query = time-lag
        right = np.searchsorted(time, query, side='right')
        left = np.clip(right-1, 0, len(time)-1)
        right = np.clip(right, 0, len(time)-1)
        supported = (query >= time[0]) & (query <= time[-1]) & valid[left] & valid[right]
        corrected[:] = np.nan
        shifted = Slerp(time, rotation)(query[supported])*mount
        corrected[supported] = shifted.as_quat()[:, [3, 0, 1, 2]]
    return corrected, {
        'alignment_method': 'Vicon prefix gyro mounting + validated constant time offset',
        'calibration_seconds': calibration_seconds, 'fit_samples': int(mask.sum()),
        'marker_from_imu_xyzw': mount.as_quat().tolist(),
        'reference_time_offset_s': float(lag), 'candidate_time_offset_s': fitted_lag,
        'time_offset_accepted': bool(accepted),
        'offset_convention': 'reference_at_imu_time(t) = pose(t - offset)',
        'prefix_zero_lag_validation_rmse_rad_s': baseline[1],
        'prefix_selected_validation_rmse_rad_s': best[1],
        'gyro_residual_median_rad_s': float(np.median(residual)),
        'gyro_residual_rmse_rad_s': float(np.sqrt(np.mean(residual**2))),
        'reference_quality': 'Vicon; constant timing/mount fitted on prefix only; no evaluation fitting',
    }
