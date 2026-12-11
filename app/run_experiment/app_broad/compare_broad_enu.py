#!/usr/bin/env python3
"""Replay ERF in ENU/NED; evaluate in ENU against VQF without reference yaw fitting."""
import argparse
import csv
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

os.environ.setdefault('MPLCONFIGDIR', '/tmp/erf-matplotlib')
import numpy as np
from scipy.io import loadmat
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from plot_broad import euler_zyx, break_wrap
from run_broad import multiply


def config_frame(text):
    frame = 'ENU'
    for line in text.splitlines():
        setting = line.split('#', 1)[0].strip()
        if '=' in setting:
            key, value = [part.strip() for part in setting.split('=', 1)]
            if key == 'ekf.frame':
                frame = value
    if frame not in ('ENU', 'NED'):
        raise ValueError('ekf.frame must be ENU or NED')
    return frame


def to_enu(q, frame):
    if frame == 'ENU':
        return q
    if frame != 'NED':
        raise ValueError('ekf.frame must be ENU or NED')
    # Known basis rotation, never fitted to ground truth.
    return multiply(np.tile([0., 2**-.5, 2**-.5, 0.], (len(q), 1)), q)


def metrics(q, ref, mask):
    """Quaternion errors in ENU after any fixed frame conversion. Never fit alignment."""
    if not mask.any():
        raise ValueError('no valid evaluation samples')
    q = q[mask] / np.linalg.norm(q[mask], axis=1)[:, None]
    ref = ref[mask] / np.linalg.norm(ref[mask], axis=1)[:, None]
    delta = multiply(q, ref * [1, -1, -1, -1])
    values = (
        2*np.arccos(np.clip(np.abs(delta[:, 0]), 0, 1)),
        2*np.arctan2(np.abs(delta[:, 3]), np.abs(delta[:, 0])),
        2*np.arccos(np.clip(np.hypot(delta[:, 0], delta[:, 3]), 0, 1)),
    )
    return {key: float(np.rad2deg(np.sqrt(np.mean(value**2))))
            for key, value in zip(('total_rmse_deg', 'heading_rmse_deg', 'inclination_rmse_deg'), values)}


def read_result(path, n, time):
    out = np.atleast_1d(np.genfromtxt(path, delimiter=',', names=True))
    if len(out) != n or not np.allclose(out['time_s'], time, atol=1e-8, rtol=0):
        raise ValueError(f'sample count/timestamp mismatch: {path}')
    if not all(np.isfinite(out[k]).all() for k in out.dtype.names):
        raise ValueError(f'nonfinite output: {path}')
    q = np.column_stack([out[k] for k in ('qw', 'qx', 'qy', 'qz')])
    if np.max(np.abs(np.linalg.norm(q, axis=1)-1)) > 1e-5:
        raise ValueError(f'quaternion norm error: {path}')
    return out, q / np.linalg.norm(q, axis=1)[:, None]


def plot_trial(path, name, time, ref, erf, vqf, warmup):
    fig, axes = plt.subplots(3, 1, figsize=(15, 9), sharex=True)
    for q, label, color in ((ref, 'Optical ground truth', 'black'),
                            (erf, 'ERF (ENU)', '#e87518'),
                            (vqf, 'VQF online 9D (ENU)', '#1976d2')):
        angles = euler_zyx(q)
        for i, ax in enumerate(axes):
            ax.plot(time, break_wrap(angles[:, i]), color=color, linewidth=.8,
                    alpha=.85, label=label)
    for ax, label in zip(axes, ('Roll', 'Pitch', 'Yaw')):
        ax.axvspan(time[0], min(warmup, time[-1]), color='gray', alpha=.12)
        ax.set_ylabel(label+' (deg)')
        ax.grid(alpha=.25)
    axes[0].legend(loc='upper right')
    axes[-1].set_xlabel('Time (s)')
    fig.suptitle(name+' — ENU, no reference-based yaw alignment\n'
                 f'Gray: first {warmup:g} s; excluded only from post-warmup metrics')
    fig.tight_layout(rect=(0, 0, 1, .94))
    fig.savefig(path, dpi=150)
    plt.close(fig)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--exe', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--data', type=Path, default=Path('data/broad/data_mat'))
    p.add_argument('--config', type=Path, default=Path('config/config.conf'))
    p.add_argument('--vqf', type=Path, default=Path('results/broad_vqf_20261024'))
    p.add_argument('--warmup', type=float, default=30.0)
    p.add_argument('--tuning-report', type=Path, help='selection.json declaring training/validation split')
    args = p.parse_args()
    if not np.isfinite(args.warmup) or args.warmup < 0:
        p.error('warmup must be finite and nonnegative')
    files = sorted(args.data.glob('*.mat'))
    if not files:
        p.error('no BROAD trials')
    frame = config_frame(args.config.read_text())
    vqf_manifest = json.loads((args.vqf/'summary.json').read_text())
    vqf_settings_path = args.vqf/'settings.json'
    vqf_settings = json.loads(vqf_settings_path.read_text()) if vqf_settings_path.exists() else dict(tauAcc=3.0,tauMag=9.0,other_parameters='VQF defaults')
    tuning = json.loads(args.tuning_report.read_text()) if args.tuning_report else None
    if {r['trial'] for r in vqf_manifest} != {f.stem for f in files}:
        p.error('VQF trial set mismatch')
    args.output.mkdir(parents=True, exist_ok=False)
    for folder in ('erf', 'vqf', 'comparisons'):
        (args.output/folder).mkdir()
    (args.output/'calibration').mkdir()
    shutil.copy2(args.config, args.output/'fusion.conf')
    (args.output/'vqf_settings.json').write_text(json.dumps(vqf_settings,indent=2)+'\n')
    if tuning:
        (args.output/'selection.json').write_text(json.dumps(tuning, indent=2)+'\n')
    repo = Path(__file__).resolve().parents[3]
    rows = []
    for file in files:
        target = args.output/'erf'/(file.stem+'.csv')
        with tempfile.TemporaryDirectory(prefix='broad-enu-') as tmp:
            source = Path(tmp)/'input.csv'
            subprocess.run([sys.executable, str(repo/'app/run_experiment/app_broad/broad_to_csv.py'),
                            str(file), str(source)], check=True, capture_output=True, text=True)
            subprocess.run([str(args.exe.resolve()), '--config', str(args.output/'fusion.conf'),
                            '--calibration', str(args.output/'calibration'/(file.stem+'.def')),
                            '--input', str(source), '--output', str(target)],
                           check=True, capture_output=True, text=True)
        data = loadmat(file)
        n = len(data['imu_acc'])
        time = np.arange(n)/float(data['sampling_rate'].item())
        out, erf = read_result(target, n, time)
        erf = to_enu(erf, frame)
        vqf_path = args.output/'vqf'/(file.stem+'.csv')
        shutil.copy2(args.vqf/(file.stem+'.csv'), vqf_path)
        vqf_out, vqf = read_result(vqf_path, n, time)
        ref = np.asarray(data['opt_quat'], dtype=float).copy()
        valid = np.isfinite(ref).all(axis=1) & (np.linalg.norm(ref, axis=1)>1e-8)
        mask = valid & data['movement'].ravel().astype(bool)
        after = mask & (time >= args.warmup)
        row = dict(trial=file.stem, samples=n, reference_samples=int(mask.sum()),
                   post_warmup_samples=int(after.sum()),
                   bias_initialized=bool(out['bias_initialized'][-1]),
                   rate_hz=float(data['sampling_rate'].item()),
                   rest_fraction=float(out['rest_detected'].mean()),
                   vqf_rest_fraction=float(vqf_out['rest_detected'].mean()),
                   heading_used_fraction=float(out['heading_used'].mean()),
                   output_frame=frame, evaluation_frame='ENU')
        if tuning:
            row['split'] = 'training' if file.stem in tuning['training_trials'] else 'validation'
        for label, q in (('erf', erf), ('vqf', vqf)):
            row[label] = dict(all_movement=metrics(q, ref, mask),
                              post_warmup=metrics(q, ref, after))
        rows.append(row)
        ref[valid] /= np.linalg.norm(ref[valid], axis=1)[:, None]
        ref[~valid] = np.nan
        plot_trial(args.output/'comparisons'/(file.stem+'.png'), file.stem,
                   time, ref, erf, vqf, args.warmup)
        (args.output/'summary.json').write_text(json.dumps(rows, indent=2)+'\n')
        print(f'{file.stem}: post-warmup total ERF={row["erf"]["post_warmup"]["total_rmse_deg"]:.3f}, '
              f'VQF={row["vqf"]["post_warmup"]["total_rmse_deg"]:.3f} deg', flush=True)
    keys = ('total_rmse_deg', 'heading_rmse_deg', 'inclination_rmse_deg')
    with (args.output/'summary.csv').open('w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['trial', 'samples', 'reference_samples', 'post_warmup_samples', 'bias_initialized', 'rate_hz', 'rest_fraction', 'vqf_rest_fraction', 'split']+
                        [f'{a}_{phase}_{k}' for a in ('erf', 'vqf')
                         for phase in ('all_movement', 'post_warmup') for k in keys])
        for r in rows:
            writer.writerow([r.get(k,'') for k in ('trial', 'samples', 'reference_samples', 'post_warmup_samples', 'bias_initialized', 'rate_hz', 'rest_fraction', 'vqf_rest_fraction', 'split')]+
                            [r[a][phase][k] for a in ('erf', 'vqf')
                             for phase in ('all_movement', 'post_warmup') for k in keys])
    lines = ['# BROAD: ERF vs VQF vs ground truth (ENU)', '',
             f'ERF rerun with {args.config}; complete configuration saved as fusion.conf.',
             f'Raw ERF CSV frame: {frame}. Metrics/plots: ENU (NED converted by fixed basis rotation).',
             f'VQF online 9D: tauAcc={vqf_settings["tauAcc"]:g} s, tauMag={vqf_settings["tauMag"]:g} s; other parameters use defaults. Settings saved separately.',
             'No ground truth initialization, yaw fit, or reference-based alignment.',
             'Both algorithms use identical valid optical movement samples and timestamps.',
             f'Post-warmup metrics exclude the first {args.warmup:g} seconds for both algorithms.',
             'This is a fixed evaluation window, not a guarantee that either filter has converged.',
             'All-movement metrics including startup are also retained in summary.csv/json.',
             'BROAD optical and magnetic north can still differ due to magnetic environment/calibration.',
             'Algorithm startup/bias mechanisms differ; ERF bias_initialized is reported separately.',
             '', f'Trials: {len(rows)}; samples: {sum(r["samples"] for r in rows):,}.', '',
             '| Mean trial RMSE (deg) | ERF all movement | VQF all movement | ERF post-warmup | VQF post-warmup |',
             '|---|---:|---:|---:|---:|']
    for k in keys:
        values = [np.mean([r[a][phase][k] for r in rows])
                  for phase in ('all_movement', 'post_warmup') for a in ('erf', 'vqf')]
        lines.append('| '+k+' | '+' | '.join(f'{v:.3f}' for v in values)+' |')
    lines += ['', 'Sampling rates (Hz): '+', '.join(f'{v:.12g}' for v in sorted({r['rate_hz'] for r in rows}))+'.',
              'Both use all original sensor samples, actual dt=1/sampling_rate, no resampling or supplied initial bias.',
              f'ERF startup bias initialized in {sum(r["bias_initialized"] for r in rows)}/{len(rows)} trials.',
              f'Mean rest fractions: ERF {np.mean([r["rest_fraction"] for r in rows]):.4f}; VQF {np.mean([r["vqf_rest_fraction"] for r in rows]):.4f}.']
    if tuning:
        lines += ['', 'ERF parameters selected on declared training trials. VQF tuning, if performed, is recorded in its selection report.',
                  'Parameter searches differ by algorithm; identical input/evaluation does not imply identical tuning budgets.',
                  tuning['limitation'], '',
                  '| Split | Trials | ERF post-warmup total RMSE | VQF post-warmup total RMSE |',
                  '|---|---:|---:|---:|']
        for split in ('training', 'validation'):
            subset = [r for r in rows if r['split']==split]
            lines.append(f'| {split} | {len(subset)} | '+
                         ' | '.join(f'{np.mean([r[a]["post_warmup"]["total_rmse_deg"] for r in subset]):.3f}' for a in ('erf','vqf'))+' |')
    lines += ['', 'Black: ground truth; orange: ERF; blue: VQF. Euler ZYX (degrees).',
              'Wrap breaks at ±180 degrees; Euler angles are singular near pitch ±90 degrees.', '']
    for r in rows:
        name = r['trial']
        lines += [f'## {name}', '', f'![{name}](comparisons/{name}.png)', '']
    (args.output/'README.md').write_text('\n'.join(lines)+'\n')


if __name__ == '__main__':
    main()
