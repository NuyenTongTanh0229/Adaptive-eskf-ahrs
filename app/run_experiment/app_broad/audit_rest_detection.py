#!/usr/bin/env python3
"""Replay BROAD and audit rest transitions against its movement-phase mask.

The complement of movement is a phase proxy, not independently annotated
sample-level physical stationarity. No reference label enters the estimator.
"""
import argparse
from concurrent.futures import ThreadPoolExecutor
import csv
import hashlib
import json
from pathlib import Path
import re
import shutil
import subprocess
import tempfile

import numpy as np
from scipy.io import loadmat

ROOT = Path(__file__).resolve().parents[3]


def intervals(mask):
    edges = np.diff(np.r_[False, mask, False].astype(np.int8))
    return list(zip(np.flatnonzero(edges == 1), np.flatnonzero(edges == -1)))


def table(path, rows):
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def confusion(rest, stationary, dt):
    tp = int(np.count_nonzero(rest & stationary))
    fp = int(np.count_nonzero(rest & ~stationary))
    fn = int(np.count_nonzero(~rest & stationary))
    tn = int(np.count_nonzero(~rest & ~stationary))
    return dict(tp_samples=tp, fp_samples=fp, fn_samples=fn, tn_samples=tn,
                tp_s=tp*dt, fp_s=fp*dt, fn_s=fn*dt, tn_s=tn*dt)


def rates(c):
    tp, fp, fn, tn = [c[k+'_samples'] for k in ('tp', 'fp', 'fn', 'tn')]
    divide = lambda a, b: a/b if b else None
    return dict(precision=divide(tp, tp+fp), recall=divide(tp, tp+fn),
                specificity=divide(tn, tn+fp), accuracy=divide(tp+tn, tp+fp+fn+tn),
                f1=divide(2*tp, 2*tp+fp+fn))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--config', type=Path, default=ROOT/'config/config.conf')
    parser.add_argument('--data', type=Path, default=ROOT/'data/broad/data_mat')
    parser.add_argument('--exe', type=Path, default=ROOT/'build/bin/fusion_replay')
    parser.add_argument('--jobs', type=int, default=2)
    args = parser.parse_args()
    files = sorted(args.data.glob('*.mat'))
    if not files or args.jobs < 1:
        parser.error('dataset empty or invalid jobs')
    args.output.mkdir(parents=True, exist_ok=False)
    for folder in ('traces', 'calibration', 'logs'):
        (args.output/folder).mkdir()
    config = args.output/'config_used.conf'
    shutil.copy2(args.config, config)
    executable = args.output/'fusion_replay'
    shutil.copy2(args.exe, executable)
    shutil.copytree(ROOT/'src', args.output/'source')
    shutil.copy2(Path(__file__), args.output/'audit_rest_detection.py')
    text = config.read_text()
    matches = re.findall(r'^\s*adaptive\.rest_min_time\s*=\s*([0-9.eE+-]+)', text, re.M)
    schema = (ROOT/'src/config/fusion_option_fields.def').read_text()
    default = re.search(r'OPTION_NAMED_FLOAT\(adaptive\.rest_min_time,\s*adaptive\.rest_min_time,\s*([0-9.eE+-]+)', schema)[1]
    rest_min = float(matches[-1] if matches else default)

    def run(file):
        data = loadmat(file)
        rate = float(data['sampling_rate'].item())
        dt = 1/rate
        n = len(data['imu_acc'])
        time = np.arange(n)*dt
        stationary = ~data['movement'].ravel().astype(bool)
        if len(stationary) != n or not np.isfinite(rate) or rate <= 0:
            raise ValueError(f'invalid dataset: {file}')
        with tempfile.TemporaryDirectory(prefix='erf-rest-audit-') as tmp:
            source, target = Path(tmp)/'input.csv', Path(tmp)/'output.csv'
            values = np.column_stack((time, np.full(n, dt), data['imu_acc']/9.81,
                                      data['imu_gyr'], data['imu_mag'], np.ones(n)))
            np.savetxt(source, values, delimiter=',', fmt=['%.17g']*11+['%d'], comments='',
                       header='time_s,dt_s,ax_g,ay_g,az_g,gx_rad_s,gy_rad_s,gz_rad_s,mx,my,mz,mag_fresh')
            process = subprocess.run([str(executable.resolve()), '--input', str(source),
                '--output', str(target), '--config', str(config.resolve()), '--calibration',
                str((args.output/'calibration'/(file.stem+'.def')).resolve())],
                capture_output=True, text=True)
            (args.output/'logs'/(file.stem+'.log')).write_text(process.stdout+process.stderr)
            if process.returncode:
                raise RuntimeError(f'{file.stem}: {process.stderr}')
            header = target.open().readline().strip().split(',')
            ti, ri = header.index('time_s'), header.index('rest_detected')
            out = np.loadtxt(target, delimiter=',', skiprows=1, usecols=(ti, ri), ndmin=2)
        if out.shape != (n, 2) or not np.allclose(out[:, 0], time, rtol=0, atol=1e-8):
            raise ValueError(f'time/sample mismatch: {file}')
        if not np.isin(out[:, 1], [0, 1]).all():
            raise ValueError(f'invalid rest flag: {file}')
        rest = out[:, 1].astype(bool)
        np.savez_compressed(args.output/'traces'/(file.stem+'.npz'),
                            rest_detected=rest, movement=~stationary, rate_hz=rate)
        events = []
        for index, (a, b) in enumerate(intervals(rest), 1):
            good = int(stationary[a:b].sum())
            events.append(dict(trial=file.stem, event=index, start_s=a*dt, end_s=b*dt,
                duration_s=(b-a)*dt, onset_in_reference_rest=bool(stationary[a]),
                reference_rest_fraction=good/(b-a), reference_rest_s=good*dt,
                reference_movement_s=(b-a-good)*dt,
                category='all_reference_rest' if good == b-a else
                         'all_reference_movement' if good == 0 else 'mixed'))
        stops = []
        for index, (a, b) in enumerate(intervals(stationary), 1):
            hits = np.flatnonzero(rest[a:b])
            stops.append(dict(trial=file.stem, interval=index, start_s=a*dt, end_s=b*dt,
                duration_s=(b-a)*dt, eligible_duration=bool((b-a)*dt >= rest_min),
                detected=bool(len(hits)), detection_delay_s=float(hits[0]*dt) if len(hits) else '',
                detected_duration_s=float(rest[a:b].sum()*dt)))
        c = confusion(rest, stationary, dt)
        row = dict(trial=file.stem, samples=n, rate_hz=rate, duration_s=n*dt,
            activations=len(events), activations_at_reference_rest=sum(e['onset_in_reference_rest'] for e in events),
            all_reference_rest_events=sum(e['category']=='all_reference_rest' for e in events),
            all_reference_movement_events=sum(e['category']=='all_reference_movement' for e in events),
            mixed_events=sum(e['category']=='mixed' for e in events),
            active_samples=int(rest.sum()), active_s=float(rest.sum()*dt),
            reference_rest_intervals=len(stops), detected_reference_rest_intervals=sum(x['detected'] for x in stops),
            **c, **rates(c))
        print(f'{file.stem}: {len(events)} activations; onset in reference rest '
              f'{row["activations_at_reference_rest"]}; active {row["active_s"]:.2f} s', flush=True)
        return row, events, stops, confusion(rest[time >= 30], stationary[time >= 30], dt)

    with ThreadPoolExecutor(max_workers=args.jobs) as pool:
        results = list(pool.map(run, files))
    rows = [x[0] for x in results]
    events = [e for x in results for e in x[1]]
    stops = [e for x in results for e in x[2]]
    pooled = {key: sum(r[key] for r in rows) for key in results[0][3]}
    post = {key: sum(x[3][key] for x in results) for key in results[0][3]}
    summary = dict(trials=len(rows), sample_count=sum(r['samples'] for r in rows),
        duration_s=sum(r['duration_s'] for r in rows),
        activation_definition='false-to-true transition; first sample true also counts; no merging or debouncing',
        reference='NOT movement: BROAD movement-phase proxy; not independently labeled physical rest',
        scope='all samples, including startup and breaks; second sample confusion also excludes first 30 s',
        rest_min_time_s=rest_min, activations=len(events),
        activations_at_reference_rest=sum(e['onset_in_reference_rest'] for e in events),
        activations_at_reference_movement=sum(not e['onset_in_reference_rest'] for e in events),
        event_categories={key: sum(e['category']==key for e in events) for key in
                          ('all_reference_rest', 'all_reference_movement', 'mixed')},
        reference_rest_intervals=len(stops),
        detected_reference_rest_intervals=sum(s['detected'] for s in stops),
        eligible_reference_rest_intervals=sum(s['eligible_duration'] for s in stops),
        eligible_detected_reference_rest_intervals=sum(s['eligible_duration'] and s['detected'] for s in stops),
        pooled={**pooled, **rates(pooled)}, post_30_seconds={**post, **rates(post)},
        config_sha256=hashlib.sha256(config.read_bytes()).hexdigest(),
        executable_sha256=hashlib.sha256(executable.read_bytes()).hexdigest(),
        source_sha256={str(p.relative_to(args.output/'source')):hashlib.sha256(p.read_bytes()).hexdigest()
                       for p in sorted((args.output/'source').rglob('*')) if p.is_file()})
    table(args.output/'per_trial.csv', rows)
    table(args.output/'events.csv', events)
    table(args.output/'reference_rest_intervals.csv', stops)
    (args.output/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(json.dumps({k:v for k,v in summary.items() if not k.endswith('sha256')}, indent=2))


if __name__ == '__main__':
    main()
