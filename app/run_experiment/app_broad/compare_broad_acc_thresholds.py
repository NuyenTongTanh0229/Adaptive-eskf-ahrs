#!/usr/bin/env python3
"""Reproduce the archived two-gate BROAD comparison using its saved executable.

The current core has one compile-time threshold for all three gates and rejects
the old bias.acc_norm_tolerance config key. Use the executable/base.conf saved
in results/broad_shared_acc_threshold_20261027 for this historical experiment.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile

import numpy as np
from scipy.io import loadmat
from compare_broad_enu import config_frame, metrics, read_result, to_enu

KEYS = ('total_rmse_deg', 'heading_rmse_deg', 'inclination_rmse_deg')
PHASES = ('all_movement', 'post_warmup')
THRESHOLDS = (.03, .08)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--exe', type=Path, required=True)
    parser.add_argument('--config', type=Path, default=Path('config/config.conf'))
    parser.add_argument('--data', type=Path, default=Path('data/broad/data_mat'))
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--warmup', type=float, default=30.)
    args = parser.parse_args()
    if not np.isfinite(args.warmup) or args.warmup < 0:
        parser.error('warmup must be finite and nonnegative')
    files = sorted(args.data.glob('*.mat'))
    if not files:
        parser.error('no BROAD trials')
    base = args.config.read_text()
    frame = config_frame(base)
    gravity_tau = 0.0
    for line in base.splitlines():
        setting = line.split('#', 1)[0].strip()
        if '=' in setting:
            key, value = (part.strip() for part in setting.split('=', 1))
            if key == 'ekf.gravity_observation_tau':
                gravity_tau = float(value)
    args.output.mkdir(parents=True, exist_ok=False)
    executable = args.output/'fusion_replay'
    shutil.copy2(args.exe, executable)
    (args.output/'base.conf').write_text(base)
    configs = {}
    for threshold in THRESHOLDS:
        folder = args.output/f'{threshold:.2f}'
        folder.mkdir()
        (folder/'calibration').mkdir()
        text = '\n'.join(line for line in base.splitlines()
                         if line.split('=', 1)[0].strip() != 'bias.acc_norm_tolerance')
        path = folder/'fusion.conf'
        path.write_text(text+f'\nbias.acc_norm_tolerance = {threshold:g}\n')
        configs[threshold] = path
    metadata = dict(exe=str(args.exe.resolve()),
                    exe_snapshot=str(executable.resolve()),
                    exe_sha256=hashlib.sha256(args.exe.read_bytes()).hexdigest(),
                    config=str(args.config.resolve()), frame=frame, warmup_s=args.warmup,
                    gravity_observation_tau_s=gravity_tau,
                    thresholds_g=THRESHOLDS, linear_threshold_g=.08,
                    evaluation='BROAD movement mask and valid optical reference; no reference alignment',
                    initialization='Cold start for every threshold/trial; independent new calibration files',
                    limitation='Comparison on this dataset, not a held-out generalization claim')
    (args.output/'settings.json').write_text(json.dumps(metadata, indent=2)+'\n')
    rows = []
    with tempfile.TemporaryDirectory(prefix='erf-shared-acc-') as directory:
        source = Path(directory)/'input.csv'
        for index, file in enumerate(files, 1):
            data = loadmat(file)
            acc, gyro, mag = [np.asarray(data[key], dtype=float)
                              for key in ('imu_acc', 'imu_gyr', 'imu_mag')]
            n = len(acc)
            rate = float(data['sampling_rate'].item())
            if not np.isfinite(rate) or rate <= 0 or n == 0:
                raise ValueError(f'invalid sampling rate or sample count: {file}')
            if any(a.shape != (n, 3) or not np.isfinite(a).all() for a in (acc, gyro, mag)):
                raise ValueError(f'invalid sensor samples: {file}')
            time = np.arange(n)/rate
            values = np.column_stack((time, np.full(n, 1/rate), acc/9.81, gyro, mag, np.ones(n)))
            np.savetxt(source, values, delimiter=',', fmt=['%.17g']*11+['%d'], comments='',
                       header='time_s,dt_s,ax_g,ay_g,az_g,gx_rad_s,gy_rad_s,gz_rad_s,mx,my,mz,mag_fresh')
            ref = np.asarray(data['opt_quat'], dtype=float)
            movement = np.asarray(data['movement']).ravel().astype(bool)
            if ref.shape != (n, 4) or movement.shape != (n,):
                raise ValueError(f'invalid reference samples: {file}')
            valid = np.isfinite(ref).all(axis=1) & (np.linalg.norm(ref, axis=1) > 1e-8)
            masks = dict(all_movement=valid & movement,
                         post_warmup=valid & movement & (time >= args.warmup))
            row = dict(trial=file.stem, samples=n,
                       counts={phase: int(mask.sum()) for phase, mask in masks.items()}, results={})
            outputs = []
            for threshold in THRESHOLDS:
                folder = configs[threshold].parent
                target = folder/(file.stem+'.csv')
                state = folder/'calibration'/(file.stem+'.def')
                result = subprocess.run([str(executable.resolve()), '--config', str(configs[threshold]),
                                         '--input', str(source), '--output', str(target),
                                         '--calibration', str(state)], capture_output=True, text=True)
                (folder/(file.stem+'.log')).write_text(result.stdout+result.stderr)
                if result.returncode:
                    raise RuntimeError(f'replay failed: {file}, {threshold}: {result.stderr}')
                out, q = read_result(target, n, time)
                q = to_enu(q, frame)
                ready = np.flatnonzero(out['bias_initialized'])
                row['results'][f'{threshold:.2f}'] = dict(
                    metrics={phase: metrics(q, ref, mask) for phase, mask in masks.items()},
                    bias_initialized=bool(len(ready)),
                    bias_initialized_time_s=float(time[ready[0]]) if len(ready) else None,
                    rest_fraction=float(out['rest_detected'].mean()),
                    calibration_saved=state.exists())
                outputs.append(out)
            row['identical_outputs'] = bool(np.array_equal(outputs[0], outputs[1]))
            row['max_abs_quaternion_difference'] = float(max(np.max(np.abs(outputs[0][key]-outputs[1][key]))
                                                            for key in ('qw', 'qx', 'qy', 'qz')))
            rows.append(row)
            (args.output/'trials.json').write_text(json.dumps(rows, indent=2)+'\n')
            a, b = [row['results'][f'{t:.2f}']['metrics']['post_warmup']['total_rmse_deg']
                    for t in THRESHOLDS]
            print(f'[{index}/{len(files)}] {file.stem}: 0.03={a:.6f}, 0.08={b:.6f} deg; '
                  f'identical={row["identical_outputs"]}', flush=True)
    aggregate = {}
    for threshold in THRESHOLDS:
        tag = f'{threshold:.2f}'
        aggregate[tag] = {}
        for phase in PHASES:
            counts = np.array([r['counts'][phase] for r in rows])
            aggregate[tag][phase] = {}
            for key in KEYS:
                errors = np.array([r['results'][tag]['metrics'][phase][key] for r in rows])
                aggregate[tag][phase][key] = dict(mean_trial=float(errors.mean()),
                                                 pooled=float(np.sqrt(np.average(errors**2, weights=counts))))
        aggregate[tag]['bias_initialized_trials'] = sum(r['results'][tag]['bias_initialized'] for r in rows)
    totals = {tag: aggregate[tag]['post_warmup']['total_rmse_deg']['mean_trial'] for tag in aggregate}
    tie = abs(totals['0.03']-totals['0.08']) <= 1e-9
    wins = {'0.03': 0, '0.08': 0, 'tie': 0}
    for row in rows:
        a, b = [row['results'][tag]['metrics']['post_warmup']['total_rmse_deg']
                for tag in ('0.03', '0.08')]
        wins['tie' if abs(a-b) <= 1e-9 else ('0.03' if a < b else '0.08')] += 1
    summary = dict(trials=len(rows), samples=sum(r['samples'] for r in rows), aggregate=aggregate,
                   identical_output_trials=sum(r['identical_outputs'] for r in rows),
                   per_trial_total_rmse_wins=wins,
                   primary_metric='mean trial total orientation RMSE on movement after warmup',
                   winner=None if tie else min(totals, key=totals.get))
    (args.output/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    with (args.output/'summary.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['trial', 'samples', 'identical_outputs', 'threshold_g', 'bias_initialized_time_s']+
                        [f'{phase}_{key}' for phase in PHASES for key in KEYS])
        for row in rows:
            for threshold in THRESHOLDS:
                r = row['results'][f'{threshold:.2f}']
                writer.writerow([row['trial'], row['samples'], row['identical_outputs'], threshold,
                                 r['bias_initialized_time_s']]+
                                [r['metrics'][phase][key] for phase in PHASES for key in KEYS])
    lines = ['# BROAD: shared accel-norm threshold comparison', '',
             f'{len(rows)} trials, {summary["samples"]:,} sensor samples per threshold.',
             'Only bias.acc_norm_tolerance differs: startup calibration and norm-based compensation share it.',
             'Linear acceleration threshold remains 0.08 g. All other options are identical.',
             'Cold starts and separate calibration files for every threshold/trial.',
             'No reference-based initialization or alignment. Optical reference is used only for scoring.',
             f'Post-warmup scores exclude the first {args.warmup:g} seconds; both scores use the BROAD movement mask.',
             'Mean trial RMSE weights trials equally; pooled RMSE weights all evaluated samples equally.', '',
             '| Window | Metric (degrees) | 0.03 mean trial | 0.08 mean trial | 0.03 pooled | 0.08 pooled |',
             '|---|---|---:|---:|---:|---:|']
    for phase in PHASES:
        for key in KEYS:
            values = [aggregate[tag][phase][key][method] for method in ('mean_trial', 'pooled')
                      for tag in ('0.03', '0.08')]
            lines.append(f'| {phase} | {key} | '+' | '.join(f'{v:.9f}' for v in values)+' |')
    lines += ['', f'Identical full CSV outputs: {summary["identical_output_trials"]}/{len(rows)} trials.',
              f'Lower post-warmup total RMSE per trial: {wins}.',
              'Startup bias initialized: '+', '.join(
                  f'{tag} g: {aggregate[tag]["bias_initialized_trials"]}/{len(rows)}'
                  for tag in ('0.03', '0.08'))+'.',
              'Primary metric: '+summary['primary_metric']+'.',
              'Result: '+('tie within 1e-9 degrees.' if tie else summary['winner']+' g has lower primary RMSE.'),
              'A small numerical RMSE advantage alone is not evidence of a meaningful improvement.',
              f'The base profile uses gravity_observation_tau={gravity_tau:g} s.',
              ('Final acceleration outputs use filtered gravity, so norm compensation primarily affects the unfiltered path.'
               if gravity_tau > 0 else 'Final acceleration outputs use the unfiltered compensation path.'),
              'Startup qualification depends on the shared threshold in both modes.',
              'This is a comparison on BROAD, not proof of a universal sensor threshold.', '',
              'Artifacts: fusion_replay executable snapshot, base.conf, per-threshold fusion.conf, raw CSVs, replay logs, calibration files,',
              'settings.json (executable hash), trials.json, summary.json and summary.csv.', '']
    (args.output/'README.md').write_text('\n'.join(lines))
    print(json.dumps(summary, indent=2), flush=True)


if __name__ == '__main__':
    main()
