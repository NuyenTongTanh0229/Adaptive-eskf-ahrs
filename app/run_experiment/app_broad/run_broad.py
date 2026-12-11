#!/usr/bin/env python3
"""Run local BROAD MAT trials through fusion_replay and evaluate optical reference.

Requires numpy/scipy; --plot additionally requires matplotlib. Reference is used
only after replay, with one constant yaw offset from the first valid reference.
No parameter tuning or reference-based filter initialization is performed.
"""
import argparse
import csv
import json
from pathlib import Path
import subprocess
import shutil
import sys
import tempfile
import numpy as np
from scipy.io import loadmat


def multiply(a, b):
    aw, ax, ay, az = np.moveaxis(a, -1, 0)
    bw, bx, by, bz = np.moveaxis(b, -1, 0)
    return np.stack((aw*bw-ax*bx-ay*by-az*bz,
                     aw*bx+ax*bw+ay*bz-az*by,
                     aw*by-ax*bz+ay*bw+az*bx,
                     aw*bz+ax*by-ay*bx+az*bw), axis=-1)


def evaluate(q, ref, movement):
    valid = np.isfinite(ref).all(axis=1) & (np.linalg.norm(ref, axis=1) > 1e-8)
    mask = valid & movement
    if not mask.any():
        raise ValueError('no valid optical reference in movement phase')
    ref = ref.copy()
    ref[valid] /= np.linalg.norm(ref[valid], axis=1)[:, None]
    q = q / np.linalg.norm(q, axis=1)[:, None]
    delta = multiply(ref[valid][0], q[valid][0] * [1, -1, -1, -1])
    yaw = 2*np.arctan2(delta[3], delta[0])
    aligned = multiply(np.array([np.cos(yaw/2), 0, 0, np.sin(yaw/2)]), q)
    def errors(estimate):
        d = multiply(estimate[mask], ref[mask]*[1, -1, -1, -1])
        total = np.rad2deg(2*np.arccos(np.clip(np.abs(d[:, 0]), 0, 1)))
        inclination = np.rad2deg(2*np.arccos(np.clip(np.sqrt(d[:, 0]**2+d[:, 3]**2), 0, 1)))
        heading = np.rad2deg(2*np.arctan2(np.abs(d[:, 3]), np.abs(d[:, 0])))
        values = (total, heading, inclination)
        return {name: float(np.sqrt(np.mean(v*v))) for name, v in zip(
            ('total_rmse_deg', 'heading_rmse_deg', 'inclination_rmse_deg'), values)}, values
    raw, _ = errors(q)
    aligned_metrics, series = errors(aligned)
    return {'reference_samples': int(mask.sum()), 'initial_yaw_offset_deg': float(np.rad2deg(yaw)),
            'raw': raw, 'initial_yaw_aligned': aligned_metrics}, mask, series


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--data', type=Path, default=Path('data/broad/data_mat'))
    p.add_argument('--exe', type=Path, default=Path('build/bin/fusion_replay'))
    p.add_argument('--config', type=Path, default=Path('config/config.conf'))
    p.add_argument('--output', type=Path, required=True, help='new directory')
    p.add_argument('--trial', action='append', help='trial filename stem; default all')
    p.add_argument('--plot', action='store_true', help='error plots for each trial')
    args = p.parse_args()
    files = sorted(args.data.glob('*.mat'))
    if args.trial:
        files = [f for f in files if f.stem in args.trial]
        if len(files) != len(set(args.trial)):
            p.error('unknown trial')
    if not files:
        p.error('no MAT trials found')
    args.output.mkdir(parents=True, exist_ok=False)
    shutil.copyfile(args.config, args.output/'fusion.conf')
    repo = Path(__file__).resolve().parents[3]
    converter = repo/'app/run_experiment/app_broad/broad_to_csv.py'
    summaries = []
    for file in files:
        target = args.output/(file.stem+'.csv')
        with tempfile.TemporaryDirectory(prefix='broad-input-') as tmp:
            source = Path(tmp)/'input.csv'
            subprocess.run([sys.executable, str(converter), str(file), str(source)],
                           check=True, capture_output=True, text=True)
            subprocess.run([str(args.exe.resolve()), '--config', str(args.config),
                            '--input', str(source), '--output', str(target)],
                           check=True, capture_output=True, text=True)
        data = loadmat(file)
        out = np.genfromtxt(target, delimiter=',', names=True)
        out = np.atleast_1d(out)
        q = np.column_stack([out[k] for k in ('qw','qx','qy','qz')])
        if len(q) != len(data['imu_acc']):
            raise ValueError('replay sample count mismatch')
        if not all(np.isfinite(out[k]).all() for k in out.dtype.names):
            raise ValueError('nonfinite replay output')
        metrics, mask, errors = evaluate(q, data['opt_quat'], data['movement'].ravel().astype(bool))
        row = {'trial': file.stem, 'samples': len(q),
               'rate_hz': float(data['sampling_rate'].item()),
               'bias_initialized': bool(out['bias_initialized'][-1]),
               'heading_used_fraction': float(np.mean(out['heading_used'])),
               'max_quaternion_norm_error': float(np.max(np.abs(np.linalg.norm(q, axis=1)-1))),
               **metrics}
        summaries.append(row)
        (args.output/'summary.json').write_text(json.dumps(summaries, indent=2)+'\n')
        print(f"{file.stem}: {len(q)} samples; aligned total RMSE {metrics['initial_yaw_aligned']['total_rmse_deg']:.3f} deg; bias initialized={row['bias_initialized']}", flush=True)
        if args.plot:
            import matplotlib
            matplotlib.use('Agg')
            import matplotlib.pyplot as plt
            fig, axes = plt.subplots(3, 1, figsize=(10, 7), sharex=True)
            for ax, values, label in zip(axes, errors, ('Total', 'Heading', 'Inclination')):
                ax.plot(out['time_s'][mask], values, linewidth=.6)
                ax.set_ylabel(label+' error (deg)'); ax.grid(alpha=.3)
            axes[-1].set_xlabel('Time (s) — valid reference during movement')
            fig.suptitle(file.stem+'\nConstant initial yaw alignment; firmware defaults')
            fig.tight_layout(); fig.savefig(args.output/(file.stem+'.png'), dpi=140); plt.close(fig)
            from plot_broad import plot_comparison
            comparison_dir = args.output/'comparisons'
            comparison_dir.mkdir(exist_ok=True)
            plot_comparison(target, file, comparison_dir/(file.stem+'.png'))
    with (args.output/'summary.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['trial','samples','bias_initialized','raw_total_rmse_deg',
                         'aligned_total_rmse_deg','aligned_heading_rmse_deg','inclination_rmse_deg'])
        for r in summaries:
            m = r['initial_yaw_aligned']
            writer.writerow([r['trial'],r['samples'],r['bias_initialized'],r['raw']['total_rmse_deg'],
                             m['total_rmse_deg'],m['heading_rmse_deg'],m['inclination_rmse_deg']])
    lines = ['# BROAD replay results', '',
             'Filter configuration saved as fusion.conf; unchanged firmware startup; all samples replayed.',
             'Metrics: valid optical reference during movement only. One constant yaw offset',
             'from the first valid reference is applied after replay; raw metrics are in summary.json.',
             'Reference is never supplied to the filter. These are replay measurements, not MCU validation.',
             'Initial-yaw alignment does not fit yaw after magnetic convergence; large heading errors may include',
             'a constant world-frame offset. Inclination error is invariant to a constant world yaw rotation.', '',
             '| Trial | Samples | Bias initialized | Total RMSE (deg) | Heading RMSE (deg) | Inclination RMSE (deg) |',
             '|---|---:|:---:|---:|---:|---:|']
    for r in summaries:
        m = r['initial_yaw_aligned']
        lines.append(f"| {r['trial']} | {r['samples']} | {r['bias_initialized']} | {m['total_rmse_deg']:.3f} | {m['heading_rmse_deg']:.3f} | {m['inclination_rmse_deg']:.3f} |")
    lines += ['', f"Trials: {len(summaries)}; total samples: {sum(r['samples'] for r in summaries):,}.",
              'Quaternion CSV and optional error plots are stored alongside this report.']
    (args.output/'README.md').write_text('\n'.join(lines)+'\n')


if __name__ == '__main__':
    main()
