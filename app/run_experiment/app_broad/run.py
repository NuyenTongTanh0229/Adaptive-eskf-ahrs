#!/usr/bin/env python3
"""Run BROAD ERF/VQF experiments and export comparison figures and error tables."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'common'))
from experiment_report import (PdfPages, summary_page, angle_metrics, write_table,
                               horizontal_chart, orientation_chart, METRIC_KEYS)
from online_vqf import OnlineVqf
from compare_broad_enu import config_frame, metrics, read_result, to_enu
import numpy as np
from scipy.io import loadmat


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--data', type=Path, default=REPO/'data/broad/data_mat')
    parser.add_argument('--exe', type=Path, default=REPO/'build/bin/fusion_replay')
    parser.add_argument('--config', type=Path, default=REPO/'config/config.conf')
    parser.add_argument('--output', type=Path, required=True, help='new experiment directory')
    parser.add_argument('--trial', action='append', help='trial stem; repeat to select multiple trials')
    parser.add_argument('--jobs', type=int, default=1, help='number of independent trials to replay concurrently')
    parser.add_argument('--warmup', type=float, default=30.)
    parser.add_argument('--vqf', type=Path, help='reuse existing ENU VQF CSVs; omitted: build and run local VQF automatically')
    args = parser.parse_args()
    if args.jobs < 1 or not np.isfinite(args.warmup) or args.warmup < 0:
        parser.error('jobs must be positive; warmup must be finite and nonnegative')
    files = sorted(args.data.glob('*.mat'))
    if args.trial:
        files = [path for path in files if path.stem in args.trial]
        if len(files) != len(set(args.trial)):
            parser.error('unknown trial')
    if not files or not args.exe.is_file():
        parser.error('no dataset trials, or replay executable missing; build fusion_replay first')
    config_text = args.config.read_text()
    frame = config_frame(config_text)
    dof = 9
    for line in config_text.splitlines():
        setting = line.split('#', 1)[0].strip()
        if '=' in setting:
            key, value = map(str.strip, setting.split('=', 1))
            if key == 'ekf.DOF':
                dof = int(value)
    if dof not in (6, 9):
        parser.error('ekf.DOF must be 6 or 9')
    if args.vqf and dof != 9:
        parser.error('external VQF CSV reuse supports 9DoF only; omit --vqf for automatic matched 6DoF')
    args.output.mkdir(parents=True, exist_ok=False)
    for folder in ('erf', 'vqf', 'calibration', 'logs', 'comparisons', 'bars'):
        (args.output/folder).mkdir()
    config = args.output/'fusion.conf'
    shutil.copy2(args.config, config)
    executable = args.output/'fusion_replay'
    shutil.copy2(args.exe, executable)

    vqf_runner = None if args.vqf else OnlineVqf(REPO, args.output, dof)
    shutil.copytree(REPO/'src', args.output/'source/erf')
    shutil.copytree(Path(__file__).resolve().parent, args.output/'source/app_broad',
                    ignore=shutil.ignore_patterns('__pycache__'))
    settings = dict(dof=dof, frame=frame, evaluation_frame='ENU', warmup_seconds=args.warmup,
                    vqf_source=str(args.vqf.resolve()) if args.vqf else 'local causal C++ VQF',
                    vqf_parameters='C++ defaults; tauAcc=3 s, tauMag=9 s' if not args.vqf else 'external CSV; see source run',
                    scoring='valid optical movement samples; no yaw/reference fitting',
                    euler_error='wrapped component differences in [-180,180); Euler ZYX',
                    mean='unweighted mean of per-trial RMSE; final CSV row MEAN',
                    plotting='up to about 6000 samples per curve; metrics use full resolution')
    (args.output/'settings.json').write_text(json.dumps(settings, indent=2)+'\n')

    def trial(file):
        data = loadmat(file)
        acc, gyro, mag = [np.asarray(data[key], dtype=float) for key in ('imu_acc', 'imu_gyr', 'imu_mag')]
        rate = float(data['sampling_rate'].item())
        n = len(acc)
        if not np.isfinite(rate) or rate <= 0 or not n or any(a.shape != (n, 3) or not np.isfinite(a).all() for a in (acc, gyro, mag)):
            raise ValueError(f'invalid sensor data: {file}')
        time = np.arange(n)/rate
        with tempfile.TemporaryDirectory(prefix='erf-broad-') as directory:
            source = Path(directory)/'input.csv'
            values = np.column_stack((time, np.full(n, 1/rate), acc/9.81, gyro, mag, np.ones(n)))
            np.savetxt(source, values, delimiter=',', fmt=['%.17g']*11+['%d'], comments='',
                       header='time_s,dt_s,ax_g,ay_g,az_g,gx_rad_s,gy_rad_s,gz_rad_s,mx,my,mz,mag_fresh')
            result = subprocess.run([str(executable.resolve()), '--input', str(source),
                                     '--output', str(args.output/'erf'/(file.stem+'.csv')),
                                     '--config', str(config), '--calibration',
                                     str(args.output/'calibration'/(file.stem+'.def'))], capture_output=True, text=True)
        (args.output/'logs'/(file.stem+'.log')).write_text(result.stdout+result.stderr)
        if result.returncode:
            raise RuntimeError(f'{file.stem}: {result.stderr}')
        out, q = read_result(args.output/'erf'/(file.stem+'.csv'), n, time)
        q = to_enu(q, frame)
        ref = np.asarray(data['opt_quat'], dtype=float)
        valid = np.isfinite(ref).all(axis=1) & (np.linalg.norm(ref, axis=1) > 1e-8)
        movement = np.asarray(data['movement']).ravel().astype(bool)
        masks = {'all_movement': valid & movement,
                 'post_warmup': valid & movement & (time >= args.warmup)}
        row = dict(trial=file.stem, samples=n, rate_hz=rate, bias_initialized=bool(out['bias_initialized'][-1]),
                   rest_fraction=float(out['rest_detected'].mean()),
                   evaluation_samples={phase: int(mask.sum()) for phase, mask in masks.items()},
                   erf={phase: {**metrics(q, ref, mask), **angle_metrics(q, ref, mask)} for phase, mask in masks.items()})
        vqf_path = args.output/'vqf'/(file.stem+'.csv')
        if args.vqf:
            shutil.copy2(args.vqf/(file.stem+'.csv'), vqf_path)
            _, vqf = read_result(vqf_path, n, time)
        else:
            vqf = vqf_runner.run(gyro, acc, mag, 1/rate, vqf_path)
        row['vqf'] = {phase: {**metrics(vqf, ref, mask), **angle_metrics(vqf, ref, mask)}
                      for phase, mask in masks.items()}
        print(f'{file.stem}: total RMSE ERF={row["erf"]["post_warmup"]["total_rmse_deg"]:.4f}, '
              f'VQF={row["vqf"]["post_warmup"]["total_rmse_deg"]:.4f} deg', flush=True)
        return row

    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        rows = list(pool.map(trial, files))
    (args.output/'summary.json').write_text(json.dumps(rows, indent=2)+'\n')
    write_table(args.output, rows)
    table = [[key.replace('_rmse_deg', ''),
              f'{np.mean([r["erf"]["post_warmup"][key] for r in rows]):.6f}',
              f'{np.mean([r["vqf"]["post_warmup"][key] for r in rows]):.6f}'] for key in METRIC_KEYS]
    with PdfPages(args.output/'report.pdf') as pdf:
        summary_page(pdf, 'BROAD orientation experiment', [
            f'Trials: {len(rows)} | Samples: {sum(r["samples"] for r in rows):,}',
            f'Output frame: {frame} | Evaluation/plots: ENU | Warmup excluded: {args.warmup:g} s',
            'Metrics: mean of trial RMSE, valid optical samples during BROAD movement phase.',
            'No reference initialization, yaw fitting or alignment. Original sensor samples and dt.',
            'Fresh state and separate calibration file for every trial; parallel trials share no state.',
            f'Startup bias initialized: {sum(r["bias_initialized"] for r in rows)}/{len(rows)} trials.',
            'Euler plots may show singularities near +/-90 degrees pitch; gray marks warmup.'],
            ('Mean RMSE after warmup (deg)', 'ERF', 'VQF'), table)
        for key in METRIC_KEYS:
            horizontal_chart(args.output/'bars'/key, [r['trial'] for r in rows]+['MEAN'],
                [r['erf']['post_warmup'][key] for r in rows]+[np.mean([r['erf']['post_warmup'][key] for r in rows])],
                [r['vqf']['post_warmup'][key] for r in rows]+[np.mean([r['vqf']['post_warmup'][key] for r in rows])],
                key.replace('_', ' ')+' — all BROAD trials', pdf)
        for file, row in zip(files, rows):
            data = loadmat(file)
            time = np.arange(len(data['imu_acc']))/float(data['sampling_rate'].item())
            _, q = read_result(args.output/'erf'/(file.stem+'.csv'), len(time), time)
            ref = np.asarray(data['opt_quat'], dtype=float).copy()
            valid = np.isfinite(ref).all(axis=1) & (np.linalg.norm(ref, axis=1) > 1e-8)
            ref[valid] /= np.linalg.norm(ref[valid], axis=1)[:, None]
            ref[~valid] = np.nan
            _, vqf = read_result(args.output/'vqf'/(file.stem+'.csv'), len(time), time)
            estimates = {'Ground truth': ref, 'ERF': to_enu(q, frame), 'VQF': vqf}
            orientation_chart(args.output/'comparisons'/file.stem, file.stem, time,
                              estimates, args.warmup, pdf)
            horizontal_chart(args.output/'bars'/(file.stem+'_angles'), ['Roll', 'Pitch', 'Yaw'],
                [row['erf']['post_warmup'][k] for k in ('roll_rmse_deg','pitch_rmse_deg','yaw_rmse_deg')],
                [row['vqf']['post_warmup'][k] for k in ('roll_rmse_deg','pitch_rmse_deg','yaw_rmse_deg')],
                file.stem+' — angle RMSE after warmup', pdf)
    print(f'Completed {len(rows)} trials -> {args.output}/report.pdf', flush=True)


if __name__ == '__main__':
    main()
