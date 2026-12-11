"""Orientation scoring and fixed postprocessing; no estimator feedback."""
import numpy as np

METRICS = ('total_rmse_deg', 'heading_rmse_deg', 'tilt_rmse_deg')


def multiply(a, b):
    aw, ax, ay, az = np.moveaxis(a, -1, 0)
    bw, bx, by, bz = np.moveaxis(b, -1, 0)
    return np.stack((aw*bw-ax*bx-ay*by-az*bz, aw*bx+ax*bw+ay*bz-az*by,
                     aw*by-ax*bz+ay*bw+az*bx, aw*bz+ax*by-ay*bx+az*bw), axis=-1)


def normalize(q):
    return q/np.linalg.norm(q, axis=1)[:, None]


def errors(q, reference):
    delta = multiply(normalize(q), normalize(reference)*[1, -1, -1, -1])
    return np.rad2deg(np.column_stack((
        2*np.arccos(np.clip(np.abs(delta[:, 0]), 0, 1)),
        2*np.arctan2(np.abs(delta[:, 3]), np.abs(delta[:, 0])),
        2*np.arccos(np.clip(np.hypot(delta[:, 0], delta[:, 3]), 0, 1)))))


def rmse(values, mask):
    if not mask.any():
        raise ValueError('no valid scoring samples')
    return dict(zip(METRICS, np.sqrt(np.mean(values[mask]**2, axis=0)).tolist()))


def align_heading(q, reference, time, valid, calibration_seconds):
    # One yaw offset from the last 5 s of the calibration prefix. It is frozen
    # for all evaluation samples and never supplied to either filter.
    mask = valid & (time >= max(0, calibration_seconds-5)) & (time < calibration_seconds)
    if mask.sum() < 10:
        raise ValueError('insufficient reference in heading calibration prefix')
    delta = multiply(reference[mask], q[mask]*[1, -1, -1, -1])
    angles = 2*np.arctan2(delta[:, 3], delta[:, 0])
    yaw = np.arctan2(np.sin(angles).mean(), np.cos(angles).mean())
    correction = np.array([np.cos(yaw/2), 0, 0, np.sin(yaw/2)])
    return multiply(correction, q), float(np.rad2deg(yaw))
