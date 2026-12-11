#!/usr/bin/env python3
"""Replay BROAD and OxIOD with current ERF and local online VQF, then score/plot."""
import os
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
os.environ.setdefault('OMP_NUM_THREADS', '1')
import argparse
from concurrent.futures import ThreadPoolExecutor, as_completed
import csv
import ctypes
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

import numpy as np

REPO = Path(__file__).resolve().parents[2]
APP = Path(__file__).resolve().parent
sys.path.insert(0, str(APP/'common'))
from comparison_metrics import METRICS, normalize, errors, rmse, align_heading, multiply
from app_oxiod.dataset import recordings, load as load_oxiod, mount_reference
from app_broad.dataset import load as load_broad


def write_json(path, value):
    temporary = path.with_suffix(path.suffix+'.tmp')
    temporary.write_text(json.dumps(value, indent=2, allow_nan=False)+'\n')
    temporary.replace(path)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def build_vqf(output):
    source = output/'source/vqf'
    source.mkdir(parents=True)
    for name in ('vqf.cpp', 'vqf.hpp'):
        shutil.copy2(REPO/'vqf/vqf/cpp'/name, source/name)
    shutil.copy2(REPO/'vqf/LICENSES/MIT.txt', source/'LICENSE')
    shutil.copy2(APP/'common/vqf_online.cpp', source/'vqf_online.cpp')
    library = output/'vqf_online.so'
    subprocess.run(['g++', '-O3', '-std=c++11', '-shared', '-fPIC', '-I'+str(source),
                    str(source/'vqf_online.cpp'), str(source/'vqf.cpp'), '-o', str(library)], check=True)
    return library


def bind_vqf(path):
    library = ctypes.CDLL(str(path.resolve()))
    array = np.ctypeslib.ndpointer(dtype=np.float64, flags='C_CONTIGUOUS')
    boolean = np.ctypeslib.ndpointer(dtype=np.bool_, flags='C_CONTIGUOUS')
    library.run_vqf.argtypes = [ctypes.c_double, ctypes.c_double, ctypes.c_ulong, array, array, array,
                               boolean, array, array, array, boolean, boolean]
    library.run_vqf.restype = None
    library.run_vqf_mode.argtypes = [ctypes.c_int] + library.run_vqf.argtypes
    library.run_vqf_mode.restype = None
    return library


def read_mode(path):
    fields = {}
    for line in path.read_text().splitlines():
        line = line.split('#', 1)[0].strip()
        if '=' in line:
            key, value = line.split('=', 1)
            fields[key.strip()] = value.strip()
    frame, dof = fields.get('ekf.frame', 'ENU'), int(fields.get('ekf.DOF', '9'))
    if frame not in ('ENU', 'NED') or dof not in (6, 9):
        raise ValueError('ekf.frame must be ENU/NED and ekf.DOF must be 6/9')
    return frame, dof


def run_record(record, args, output, vqf):
    dataset, name, path = record
    base = output/dataset
    metrics_path = base/'metrics'/(name+'.json')
    if args.resume and metrics_path.exists():
        return json.loads(metrics_path.read_text())
    data = load_broad(path) if dataset == 'broad' else load_oxiod(path, args.oxiod)
    time, acc, gyro, mag = (np.asarray(data[k], dtype=float) for k in ('time', 'acc', 'gyro', 'mag'))
    n = len(time)
    dt = 1/data['meta']['rate_hz']
    if any(a.shape != (n, 3) or not np.isfinite(a).all() for a in (acc, gyro, mag)):
        raise ValueError('invalid input sensor arrays')
    target = base/'erf'/(name+'.csv')
    calibration = base/'calibration'/(name+'.def')
    # An interrupted record is replayed with fresh state; completed records have
    # a committed metrics JSON and are returned above when resuming.
    for own_file in (target, calibration):
        if own_file.exists():
            own_file.unlink()
    with tempfile.TemporaryDirectory(prefix='erf-two-datasets-') as directory:
        source = Path(directory)/'input.csv'
        values = np.column_stack((time, np.full(n, dt), acc, gyro, mag, data['fresh']))
        np.savetxt(source, values, delimiter=',', fmt=['%.17g']*11+['%d'], comments='',
                   header='time_s,dt_s,ax_g,ay_g,az_g,gx_rad_s,gy_rad_s,gz_rad_s,mx,my,mz,mag_fresh')
        result = subprocess.run([str((output/'fusion_replay').resolve()), '--config', str(output/'fusion.conf'),
                                 '--input', str(source), '--output', str(target),
                                 '--calibration', str(calibration)], capture_output=True, text=True)
    (base/'logs'/(name+'.log')).write_text(result.stdout+result.stderr)
    if result.returncode:
        raise RuntimeError(result.stderr.strip())
    raw = np.loadtxt(target, delimiter=',', skiprows=1, ndmin=2)
    with target.open() as stream:
        columns = stream.readline().strip().split(',')
    if len(raw) != n or not np.isfinite(raw).all() or not np.allclose(raw[:, 0], time, rtol=0, atol=1e-8):
        raise ValueError('ERF output sample/timestamp/finite mismatch')
    if np.max(np.abs(np.linalg.norm(raw[:, 1:5], axis=1)-1)) > 1e-5:
        raise ValueError('ERF quaternion normalization failed')
    erf = normalize(raw[:, 1:5])
    if getattr(args, 'frame', 'ENU') == 'NED':
        erf = multiply(np.array([0., 2**-.5, 2**-.5, 0.]), erf)
    q, bias, sigma = np.empty((n, 4)), np.empty((n, 3)), np.empty(n)
    rest, disturbed = np.empty(n, dtype=bool), np.empty(n, dtype=bool)
    fresh_times = time[data['fresh']]
    mag_dt = float(np.median(np.diff(fresh_times))) if len(fresh_times)>1 else dt
    vqf.run_vqf_mode(getattr(args, 'dof', 9), dt, mag_dt, n, np.ascontiguousarray(gyro), np.ascontiguousarray(acc*9.81),
               np.ascontiguousarray(mag), np.ascontiguousarray(data['fresh']), q, bias, sigma, rest, disturbed)
    if not all(np.isfinite(a).all() for a in (q, bias, sigma)) or np.max(np.abs(np.linalg.norm(q, axis=1)-1)) > 1e-6:
        raise ValueError('invalid VQF output')
    np.savetxt(base/'vqf'/(name+'.csv'), np.column_stack((time, q, bias, sigma, rest, disturbed)),
               delimiter=',', fmt='%.10g', comments='',
               header='time_s,qw,qx,qy,qz,bias_x,bias_y,bias_z,bias_sigma,rest_detected,mag_dist_detected')
    row = {'dataset': dataset, 'trial': name, 'samples': n, **data['meta'],
           'frame_raw_erf': getattr(args, 'frame', 'ENU'), 'comparison_frame': 'ENU',
           'dof': getattr(args, 'dof', 9), 'duration_s': float(time[-1]), 'mag_fresh_fraction': float(data['fresh'].mean()), 'vqf_mag_dt_s': mag_dt,
           'erf_bias_initialized': bool(raw[-1, columns.index('bias_initialized')]),
           'erf_rest_fraction': float(raw[:, columns.index('rest_detected')].mean()),
           'vqf_rest_fraction': float(rest.mean()), 'vqf_mag_disturbed_fraction': float(disturbed.mean())}
    reference = data['ref']
    valid = data['valid']
    if dataset == 'oxiod':
        try:
            reference, alignment = mount_reference(data, args.warmup)
            valid = valid & np.isfinite(reference).all(axis=1)
            # Shifted poses used to fit yaw must still originate inside the prefix.
            prefix_valid = valid & ((time-alignment.get('reference_time_offset_s', 0.)) < args.warmup)
            erf, alignment['erf_heading_offset_deg'] = align_heading(erf, reference, time, prefix_valid, args.warmup)
            q, alignment['vqf_heading_offset_deg'] = align_heading(q, reference, time, prefix_valid, args.warmup)
            row['alignment'] = alignment
        except ValueError as exc:
            row.update(status='ran_unscored', scoring_error=str(exc), scoring_samples=0)
            write_json(metrics_path, row)
            return row
    mask = valid & (time >= args.warmup)
    if dataset == 'broad':
        mask &= data['movement']
    erf_errors, vqf_errors = errors(erf, reference), errors(q, reference)
    row.update(status='scored', scoring_samples=int(mask.sum()),
               erf=rmse(erf_errors, mask), vqf=rmse(vqf_errors, mask))
    np.savez_compressed(base/'scores'/(name+'.npz'), time_s=time,
                        reference=reference.astype('float32'), erf=erf.astype('float32'), vqf=q.astype('float32'),
                        erf_errors_deg=erf_errors.astype('float32'), vqf_errors_deg=vqf_errors.astype('float32'),
                        evaluation_mask=mask, valid_reference_mask=valid)
    write_json(metrics_path, row)
    return row


def export_tables(output, rows):
    write_json(output/'summary.json', rows)
    columns = ['dataset', 'trial', 'category', 'reference_kind', 'status', 'samples', 'scoring_samples',
               'erf_bias_initialized']+[f'{algorithm}_{metric}' for algorithm in ('erf', 'vqf') for metric in METRICS]
    with (output/'summary.csv').open('w', newline='') as stream:
        writer = csv.writer(stream); writer.writerow(columns)
        for row in rows:
            writer.writerow([row.get(k, '') for k in columns[:8]]+
                            [row.get(a, {}).get(m, '') for a in ('erf', 'vqf') for m in METRICS])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--broad', type=Path, default=REPO/'data/broad/data_mat')
    p.add_argument('--oxiod', type=Path, default=REPO/'data/Oxford Inertial Odometry Dataset')
    p.add_argument('--config', type=Path, default=REPO/'config/config.conf')
    p.add_argument('--exe', type=Path, default=REPO/'build/bin/fusion_replay')
    p.add_argument('--dataset', choices=('both', 'broad', 'oxiod'), default='both')
    p.add_argument('--jobs', type=int, default=2)
    p.add_argument('--warmup', type=float, default=30.)
    p.add_argument('--limit', type=int, help='smoke check: first N records per dataset')
    p.add_argument('--select', action='append', help='select records by source path substring')
    p.add_argument('--resume', action='store_true')
    p.add_argument('--skip-report', action='store_true', help='export scores only; app/run.py builds the public reports')
    args = p.parse_args()
    if args.jobs < 1 or args.warmup <= 5 or not np.isfinite(args.warmup):
        p.error('jobs must be positive and warmup must be finite and >5 s')
    output = args.output.resolve()
    args.frame, args.dof = read_mode(args.config)
    records = []
    if args.dataset in ('both', 'broad'):
        selected = sorted(args.broad.glob('*.mat'))
        if args.select: selected = [f for f in selected if any(s in str(f) for s in args.select)]
        records += [('broad', f.stem, f) for f in selected[:args.limit]]
    if args.dataset in ('both', 'oxiod'):
        selected = recordings(args.oxiod)
        if args.select: selected = [f for f in selected if any(s in str(f) for s in args.select)]
        for f in selected[:args.limit]:
            name = '__'.join(f.relative_to(args.oxiod).with_suffix('').parts).replace(' ', '_')
            records.append(('oxiod', name, f))
    if not records: p.error('no selected records')
    if args.resume:
        if digest(output/'fusion.conf') != digest(args.config) or digest(output/'fusion_replay') != digest(args.exe):
            p.error('cannot resume with a different ERF binary/config')
        settings = json.loads((output/'settings.json').read_text())
        if settings['warmup_seconds'] != args.warmup:
            p.error('cannot change warmup when resuming')
        library = output/'vqf_online.so'
    else:
        output.mkdir(parents=True, exist_ok=False)
        for dataset in ('broad', 'oxiod'):
            for sub in ('erf', 'vqf', 'calibration', 'logs', 'metrics', 'scores'):
                (output/dataset/sub).mkdir(parents=True)
        shutil.copy2(args.exe, output/'fusion_replay')
        shutil.copy2(args.config, output/'fusion.conf')
        shutil.copytree(REPO/'src', output/'source/src')
        shutil.copytree(APP, output/'source/app/run_experiment', ignore=shutil.ignore_patterns('__pycache__'))
        # Tests are an optional development checkout, not a replay dependency.
        if (REPO/'tests').is_dir():
            shutil.copytree(REPO/'tests', output/'source/tests', ignore=shutil.ignore_patterns('__pycache__'))
        shutil.copytree(REPO/'config', output/'source/config', ignore=shutil.ignore_patterns('*.calibration.def'))
        shutil.copy2(REPO/'CMakeLists.txt', output/'source/CMakeLists.txt')
        (output/'source/app/embed').mkdir(parents=True)
        for name in ('fusion_task.c', 'fusion_task.h'):
            shutil.copy2(REPO/'app/embed'/name, output/'source/app/embed'/name)
        library = build_vqf(output)
        settings = {'created_utc': datetime.now(timezone.utc).isoformat(), 'erf_binary_sha256': digest(output/'fusion_replay'),
                    'config_sha256': digest(output/'fusion.conf'),
                    'vqf_revision': subprocess.check_output(['git', '-C', str(REPO/'vqf'), 'rev-parse', 'HEAD'], text=True).strip(),
                    'vqf': {'mode': f'causal online {args.dof}D', 'tauAcc': 3., 'tauMag': 9., 'other_parameters': 'C++ defaults'},
                    'warmup_seconds': args.warmup, 'same_magnetic_freshness': True,
                    'broad_alignment': 'None; absolute ENU; valid optical movement samples after warmup',
                    'oxiod_alignment': 'Vicon marker/IMU mount and validated constant time offset: prefix gyro/marker velocities; yaw offset: last 5 s of prefix; all scoring after prefix',
                    'oxiod_scope': 'Synchronized Vicon ground truth only; Tango excluded',
                    'tuning': 'No parameter search; current ERF BROAD profile used for both datasets; VQF defaults',
                    'record_count': len(records), 'command': sys.argv, 'numpy': np.__version__}
        write_json(output/'settings.json', settings)
    vqf = bind_vqf(library)
    rows, failures = [], []
    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        tasks = {pool.submit(run_record, record, args, output, vqf): record for record in records}
        for future in as_completed(tasks):
            record = tasks[future]
            try:
                row = future.result(); rows.append(row)
                detail = (f'ERF={row["erf"][METRICS[0]]:.3f}, VQF={row["vqf"][METRICS[0]]:.3f} deg'
                          if row['status'] == 'scored' else row.get('scoring_error', 'unscored'))
                print(f'[{len(rows)+len(failures)}/{len(records)}] {record[0]}/{record[1]}: {detail}', flush=True)
            except Exception as exc:
                failures.append({'dataset': record[0], 'trial': record[1], 'source': str(record[2]), 'error': repr(exc)})
                print(f'FAILED {record[1]}: {exc}', flush=True)
            write_json(output/'progress.json', {'completed': len(rows), 'failed': len(failures), 'total': len(records)})
            write_json(output/'failures.json', failures)
    rows.sort(key=lambda r: (r['dataset'], r['trial']))
    export_tables(output, rows)
    for dataset in ('broad', 'oxiod'):
        export_tables(output/dataset, [r for r in rows if r['dataset'] == dataset])
    if not args.skip_report:
        from comparison_plots import make_report
        make_report(output, rows, settings)
    print(f'Complete: {len(rows)}/{len(records)} records; failures={len(failures)}; {output}', flush=True)
    if failures: raise SystemExit(1)


if __name__ == '__main__':
    main()
