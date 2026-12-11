#!/usr/bin/env python3
"""Overlay replay orientation and BROAD optical ground truth; no filter rerun.

Requires numpy, scipy, matplotlib. Euler ZYX angles are displayed in degrees.
Left: raw firmware world frame. Right: one constant initial yaw alignment,
matching run_broad.py. Ground truth is used only for plotting/evaluation.
"""
import argparse
import os
from pathlib import Path
os.environ.setdefault('MPLCONFIGDIR', '/tmp/erf-matplotlib')
import numpy as np
from scipy.io import loadmat
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def euler_zyx(q):
    w, x, y, z = q.T
    return np.rad2deg(np.column_stack((
        np.arctan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
        np.arcsin(np.clip(2*(w*y-z*x), -1, 1)),
        np.arctan2(2*(w*z+x*y), 1-2*(y*y+z*z)))))


def break_wrap(values):
    values = values.copy()
    jumps = np.flatnonzero(np.abs(np.diff(values)) > 180)+1
    values[jumps] = np.nan
    return values


def plot_comparison(csv_path, mat_path, output, estimate_label='Filter estimate'):
    out = np.atleast_1d(np.genfromtxt(csv_path, delimiter=',', names=True))
    data = loadmat(mat_path)
    ref = np.asarray(data['opt_quat'], dtype=float).copy()
    q = np.column_stack([out[k] for k in ('qw','qx','qy','qz')])
    if q.shape != ref.shape:
        raise ValueError(f'{csv_path}: sample count mismatch')
    time = out['time_s']
    rate = float(data['sampling_rate'].item())
    if not np.allclose(time, np.arange(len(time))/rate, atol=1e-8, rtol=0):
        raise ValueError('replay timestamps do not match BROAD sample times')
    valid = np.isfinite(ref).all(axis=1) & (np.linalg.norm(ref, axis=1)>1e-8)
    if not valid.any() or not np.isfinite(q).all():
        raise ValueError('invalid quaternion data')
    q /= np.linalg.norm(q, axis=1)[:, None]
    ref[valid] /= np.linalg.norm(ref[valid], axis=1)[:, None]
    ref[~valid] = np.nan
    index = np.flatnonzero(valid)[0]
    # Vertical component and scalar of ref * conjugate(q): project onto yaw.
    rw, rx, ry, rz = ref[index]
    qw, qx, qy, qz = q[index]
    dw = rw*qw+rx*qx+ry*qy+rz*qz
    dz = -rw*qz-rx*qy+ry*qx+rz*qw
    yaw = 2*np.arctan2(dz, dw)
    c, s = np.cos(yaw/2), np.sin(yaw/2)
    w, x, y, z = q.T
    aligned = np.column_stack((c*w-s*z, c*x-s*y, c*y+s*x, c*z+s*w))
    reference = euler_zyx(ref)
    fig, axes = plt.subplots(3, 2, figsize=(15, 9), sharex=True, sharey='row')
    for column, estimate in enumerate((q, aligned)):
        angles = euler_zyx(estimate)
        for i, label in enumerate(('Roll', 'Pitch', 'Yaw')):
            ax = axes[i, column]
            ax.plot(time, break_wrap(reference[:, i]), color='black', linewidth=1.1,
                    label='Optical ground truth', zorder=2)
            ax.plot(time, break_wrap(angles[:, i]), color='#e87518', linewidth=.8,
                    alpha=.85, label=estimate_label, zorder=3)
            ax.set_ylabel(label+' (deg)'); ax.grid(alpha=.25)
        axes[0, column].legend(loc='upper right', fontsize=8)
        axes[2, column].set_xlabel('Time (s)')
    axes[0, 0].set_title('Raw output world frame')
    axes[0, 1].set_title(f'Constant initial yaw alignment ({np.rad2deg(yaw):.2f} deg)')
    fig.suptitle(Path(csv_path).stem+' — '+estimate_label+' vs optical ground truth\n'
                 'Euler ZYX; no reference fed into filter; no alignment after heading convergence', fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, .94))
    fig.savefig(output, dpi=150)
    plt.close(fig)
    return float(np.rad2deg(yaw))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--data', type=Path, default=Path('data/broad/data_mat'))
    p.add_argument('--results', type=Path, default=Path('resultes/broad_replay'))
    p.add_argument('--trial', action='append', help='trial stem; default all existing results')
    args = p.parse_args()
    files = sorted(args.results.glob('*.csv'))
    files = [f for f in files if (args.data/(f.stem+'.mat')).exists()]
    if args.trial:
        files = [f for f in files if f.stem in args.trial]
        if len(files) != len(set(args.trial)):
            p.error('trial not found')
    if not files:
        p.error('no replay trials found')
    folder = args.results/'comparisons'
    folder.mkdir(exist_ok=True)
    lines = ['# Filter vs optical ground truth', '',
             'Black: BROAD optical opt_quat. Orange: filter estimate. Euler ZYX, degrees.',
             'Left: raw output. Right: constant initial yaw alignment, same as summary metrics.',
             'No reference is supplied to the filter; no parameter tuning or heading fit after convergence.',
             'Angles wrap at ±180 degrees; lines break at wrap crossings. Euler angles are singular near ±90 pitch.', '',
             '| Trial | Comparison |', '|---|---|']
    for csv_path in files:
        target = folder/(csv_path.stem+'.png')
        plot_comparison(csv_path, args.data/(csv_path.stem+'.mat'), target)
        lines.append(f'| {csv_path.stem} | [Plot]({target.name}) |')
        print(target, flush=True)
    (folder/'README.md').write_text('\n'.join(lines)+'\n')


if __name__ == '__main__':
    main()
