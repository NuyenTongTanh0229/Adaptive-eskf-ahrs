#!/usr/bin/env python3
"""One entry point for dataset replay, CSV export and comparison reports."""
import os
os.environ['OPENBLAS_NUM_THREADS'] = '1'
os.environ['OMP_NUM_THREADS'] = '1'
import argparse
from concurrent.futures import ProcessPoolExecutor
from datetime import datetime, timezone
import csv
import html
import json
from pathlib import Path
import shutil
import subprocess
import sys

import numpy as np

REPO = Path(__file__).resolve().parents[1]
EXPERIMENT = REPO/'app/run_experiment'
sys.path.insert(0, str(EXPERIMENT/'common'))
from comparison_metrics import METRICS, normalize
from report import plt, euler
from comparison_plots import aggregate, bars


def write_csv(path, rows, fields=None):
    if fields is None:
        fields = list(rows[0]) if rows else []
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def export_record(task):
    cache, destination, row, warmup, max_points = task
    cache, destination = Path(cache), Path(destination)
    name = row['trial']
    csv_dir = destination/'csv_results'/name
    csv_dir.mkdir(parents=True)
    for algorithm in ('erf', 'vqf'):
        shutil.copy2(cache/algorithm/(name+'.csv'), csv_dir/(algorithm+'_raw.csv'))
    (csv_dir/'metadata.json').write_text(json.dumps(row, indent=2)+'\n')
    if row['status'] != 'scored':
        return []
    with np.load(cache/'scores'/(name+'.npz')) as saved:
        time = saved['time_s']
        valid, mask = saved['valid_reference_mask'], saved['evaluation_mask']
        quats = [normalize(saved[k].astype(float)) for k in ('reference', 'erf', 'vqf')]
        angles = [euler(q) for q in quats]
        physical = [saved[k+'_errors_deg'].astype(float) for k in ('erf', 'vqf')]
    headers = ['time_s', 'reference_valid', 'evaluation_mask']
    arrays = [time, valid, mask]
    for label, q, rpy in zip(('reference', 'erf', 'vqf'), quats, angles):
        headers += [label+'_'+k for k in ('qw', 'qx', 'qy', 'qz', 'roll_deg', 'pitch_deg', 'heading_deg')]
        arrays.extend([q, rpy])
    for algorithm, values in zip(('erf', 'vqf'), physical):
        headers += [algorithm+'_'+k+'_error_deg' for k in ('total', 'heading', 'tilt')]
        arrays.append(values)
    # Full-rate, evaluated ENU values; raw filter outputs are retained separately.
    np.savetxt(csv_dir/'comparison_enu.csv', np.column_stack(arrays), delimiter=',',
               header=','.join(headers), comments='', fmt='%.9g')
    metrics = []
    for algorithm, values, rpy in zip(('erf', 'vqf'), physical, angles[1:]):
        delta = (rpy-angles[0]+180) % 360-180
        squared = np.sum(values[mask]**2, axis=0)
        count = int(mask.sum())
        metrics.append({'trial': name, 'category': row['category'], 'reference_kind': row['reference_kind'],
                        'algorithm': algorithm, 'samples': count,
                        **dict(zip(METRICS, np.sqrt(squared/count).tolist())),
                        **dict(zip(('roll_rmse_deg', 'pitch_rmse_deg', 'yaw_rmse_deg'),
                                   np.sqrt(np.mean(delta[mask]**2, axis=0)).tolist())),
                        'loss_total_deg2': float(squared[0]/count),
                        'sum_squared_total_deg2': float(squared[0])})
    write_csv(csv_dir/'errors.csv', metrics)
    plots = destination/'visualize'
    stride = max(1, int(np.ceil(len(time)/max_points)))
    indices = np.unique(np.r_[np.arange(0, len(time), stride), len(time)-1])
    note = 'Tango: DIAGNOSTIC ONLY, unverified timing/yaw' if 'Tango' in row['reference_kind'] else row['scoring_status']
    for error_plot in (False, True):
        fig, axes = plt.subplots(3, 1, figsize=(13, 8), sharex=True)
        if error_plot:
            series, labels, names, colors = physical, ('ERF', 'VQF'), ('Total', 'Heading', 'Tilt'), ('#e87518', '#1976d2')
        else:
            series, labels, names, colors = angles, ('Reference', 'ERF', 'VQF'), ('Roll', 'Pitch', 'Heading'), ('#333333', '#e87518', '#1976d2')
        for values, label, color in zip(series, labels, colors):
            for axis, ax in enumerate(axes):
                y = values[indices, axis].copy()
                if not error_plot:
                    y[np.flatnonzero(np.abs(np.diff(y)) > 180)+1] = np.nan
                ax.plot(time[indices], y, label=label, color=color, linewidth=.8)
        for ax, label in zip(axes, names):
            ax.axvspan(time[0], min(time[-1], warmup), color='gray', alpha=.13)
            ax.set_ylabel(label+(' error' if error_plot else '')+' (deg)')
            ax.grid(alpha=.25)
        axes[0].legend(loc='upper right', ncol=3)
        axes[-1].set_xlabel('Time (s)')
        fig.suptitle(name+'\n'+note+'\nENU; gray prefix excluded from scoring', fontsize=10)
        fig.tight_layout(rect=(0, 0, 1, .91))
        fig.savefig(plots/(name+('_orientation_errors.png' if error_plot else '_roll_pitch_heading.png')), dpi=130)
        plt.close(fig)
    return metrics


def publish(cache, output, datasets, warmup, jobs, max_points):
    rows = json.loads((cache/'summary.json').read_text())
    for dataset in datasets:
        selected = [r for r in rows if r['dataset'] == dataset
                    and (dataset != 'oxiod' or r['reference_kind'] == 'Vicon')]
        if dataset == 'oxiod':
            for row in selected:
                if row['status'] == 'scored' and not row.get('alignment', {}).get('alignment_method', '').startswith('Vicon prefix gyro'):
                    raise ValueError('OxIOD scores require marker/IMU and time registration; replay this cache')
        if not selected:
            continue
        destination = output/dataset
        destination.mkdir()
        (destination/'csv_results').mkdir()
        (destination/'visualize').mkdir()
        shutil.copy2(cache/'fusion.conf', destination/'config_used.conf')
        if dataset == 'oxiod':
            alignment_rows = []
            for row in selected:
                alignment = row.get('alignment', {})
                alignment_rows.append({
                    'trial': row['trial'], 'status': row['status'],
                    'marker_from_imu_xyzw': json.dumps(alignment.get('marker_from_imu_xyzw')),
                    **{key: alignment.get(key, '') for key in (
                        'reference_time_offset_s', 'time_offset_accepted',
                        'candidate_time_offset_s', 'fit_samples', 'calibration_seconds',
                        'gyro_residual_rmse_rad_s', 'prefix_zero_lag_validation_rmse_rad_s',
                        'prefix_selected_validation_rmse_rad_s',
                        'erf_heading_offset_deg', 'vqf_heading_offset_deg')},
                    'scoring_error': row.get('scoring_error', '')})
            write_csv(destination/'csv_results/reference_alignment.csv', alignment_rows)
        tasks = [(cache/dataset, destination, row, warmup, max_points) for row in selected]
        metrics = []
        with ProcessPoolExecutor(max_workers=jobs) as pool:
            for i, result in enumerate(pool.map(export_record, tasks), 1):
                metrics.extend(result)
                print(f'Export {dataset}: {i}/{len(tasks)}', flush=True)
        write_csv(destination/'csv_results/per_record_errors.csv', metrics)
        totals = []
        scored = [r for r in selected if r['status'] == 'scored']
        groups = sorted(set(r['reference_kind'] for r in scored))
        for group in groups:
            subset = [r for r in scored if r['reference_kind'] == group]
            summary = aggregate(subset)
            for algorithm in ('erf', 'vqf'):
                pooled = summary[algorithm+'_pooled']
                totals.append({'group': group, 'algorithm': algorithm, 'records': len(subset),
                               'scoring_samples': summary['scoring_samples'], **pooled,
                               'loss_total_deg2': pooled[METRICS[0]]**2,
                               'sum_squared_total_deg2': pooled[METRICS[0]]**2*summary['scoring_samples'],
                               **{'mean_record_'+key: summary[algorithm][key] for key in METRICS}})
            for start in range(0, len(subset), 20):
                chunk = subset[start:start+20]
                fig = bars([r['trial'] for r in chunk], chunk, dataset.upper()+' / '+group,
                           'Per-record RMSE. Scores use full-rate samples.')
                fig.savefig(destination/'visualize'/f'{group.split()[0].lower()}_errors_{start//20+1:02d}.png', dpi=140, bbox_inches='tight')
                plt.close(fig)
        if groups:
            pooled_rows = []
            for group in groups:
                summary = aggregate([r for r in scored if r['reference_kind'] == group])
                pooled_rows.append({a: summary[a+'_pooled'] for a in ('erf', 'vqf')})
            fig = bars(groups, pooled_rows, dataset.upper()+' / sample-pooled RMSE',
                       'Groups remain separate. Loss = mean squared total quaternion angle (deg²).')
            fig.savefig(destination/'visualize/total_errors.png', dpi=140, bbox_inches='tight')
            plt.close(fig)
        write_csv(destination/'csv_results/total_errors.csv', totals)
        lines = [f'Dataset: {dataset}', f'Run cache: {cache}', f'Records completed: {len(selected)}',
                 f'Scored: {len(scored)}; unscored: {len(selected)-len(scored)}; warmup: {warmup:g} s',
                 'Loss total = mean squared quaternion angular error, deg^2.',
                 'Pooled RMSE = sqrt(sum squared errors / scoring samples); mean-record RMSE is separate.',
                 'CSV comparison frame: ENU. Raw ERF frame/DOF are recorded in metadata.json.',
                 'OxIOD mounting/yaw fitted on prefix only; reference never enters either estimator.',
                 'OxIOD scope: synchronized Vicon pairs only; Tango excluded.', '',
                 'Group | Algorithm | Records | Samples | Total RMSE | Heading RMSE | Tilt RMSE | Loss deg^2']
        for r in totals:
            lines.append(f'{r["group"]} | {r["algorithm"].upper()} | {r["records"]} | {r["scoring_samples"]} | '
                         f'{r[METRICS[0]]:.6f} | {r[METRICS[1]]:.6f} | {r[METRICS[2]]:.6f} | {r["loss_total_deg2"]:.6f}')
        lines += ['', 'Mean per-record RMSE (degrees; each recording has equal weight):',
                  'Group | Algorithm | Total RMSE | Heading RMSE | Tilt RMSE']
        for r in totals:
            lines.append(f'{r["group"]} | {r["algorithm"].upper()} | '
                         + ' | '.join(f'{r["mean_record_"+key]:.6f}' for key in METRICS))
        for r in selected:
            if r['status'] != 'scored': lines.append(f'UNSCORED {r["trial"]}: {r.get("scoring_error", "")}')
        (destination/'summary.log').write_text('\n'.join(lines)+'\n')
        links = ['<html><meta charset="utf-8"><title>ERF / VQF</title><body>',
                 f'<h1>{dataset.upper()}: ERF / VQF / reference</h1>',
                 '<p><a href="summary.log">Summary log</a> · <a href="csv_results/total_errors.csv">Total errors</a> · <a href="visualize/total_errors.png">Total error chart</a></p>',
                 '<p>CSV and scores use full-rate samples.</p>']
        if dataset == 'oxiod':
            links.append('<p>Vicon only; marker/IMU mount and time offset registered on the prefix before scoring. '
                         '<a href="csv_results/reference_alignment.csv">Reference alignment per recording</a></p>')
        links.append('<ul>')
        for r in scored:
            name = html.escape(r['trial'], quote=True)
            links.append(f'<li>{name}: <a href="visualize/{name}_roll_pitch_heading.png">roll/pitch/heading</a> · <a href="visualize/{name}_orientation_errors.png">errors</a> · <a href="csv_results/{name}/comparison_enu.csv">CSV</a></li>')
        (destination/'index.html').write_text('\n'.join(links+['</ul></body></html>']))
        print('\n'.join(lines), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dataset', choices=('all', 'broad', 'oxiod'), default='all')
    parser.add_argument('--data', type=Path, default=REPO/'data')
    parser.add_argument('--output', type=Path, default=REPO/'Results')
    parser.add_argument('--config', type=Path, default=REPO/'config/config.conf')
    parser.add_argument('--jobs', type=int, default=2)
    parser.add_argument('--warmup', type=float, default=30)
    parser.add_argument('--limit', type=int, help='first N recordings per dataset (smoke check)')
    parser.add_argument('--select', action='append', help='source path substring; repeat to include more')
    parser.add_argument('--max-points', type=int, default=4000, help='plot points only; scoring/export remain full rate')
    parser.add_argument('--from-run', type=Path, help='export an existing run_compare cache without replay')
    args = parser.parse_args()
    if args.jobs < 1 or args.max_points < 2 or not np.isfinite(args.warmup) or args.warmup <= 5 or (args.limit is not None and args.limit < 1):
        parser.error('jobs/limit must be positive, max-points >=2, warmup finite and >5 seconds')
    datasets = ['broad', 'oxiod'] if args.dataset == 'all' else [args.dataset]
    output = args.output.resolve()
    for dataset in datasets:
        if (output/dataset).exists():
            parser.error(f'{output/dataset} already exists; choose --output to keep existing results')
    if args.from_run:
        cache = args.from_run.resolve()
        settings = json.loads((cache/'settings.json').read_text())
        args.warmup = settings['warmup_seconds']
    else:
        if not args.config.is_file(): parser.error(f'missing config: {args.config}')
        for dataset in datasets:
            folder = args.data/('broad/data_mat' if dataset == 'broad' else 'Oxford Inertial Odometry Dataset')
            if not folder.is_dir(): parser.error(f'missing dataset directory: {folder}')
        subprocess.run(['cmake', '-S', str(REPO), '-B', str(REPO/'build')], check=True)
        subprocess.run(['cmake', '--build', str(REPO/'build'), '--target', 'fusion_replay', '-j', str(args.jobs)], check=True)
        cache = output/'.runs'/datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S_%fZ')
        command = [sys.executable, str(EXPERIMENT/'run_compare.py'), '--output', str(cache),
                   '--dataset', 'both' if args.dataset == 'all' else args.dataset,
                   '--broad', str(args.data.resolve()/'broad/data_mat'),
                   '--oxiod', str(args.data.resolve()/'Oxford Inertial Odometry Dataset'),
                   '--config', str(args.config.resolve()), '--jobs', str(args.jobs),
                   '--warmup', str(args.warmup), '--skip-report']
        if args.limit is not None: command += ['--limit', str(args.limit)]
        for selection in args.select or []: command += ['--select', selection]
        subprocess.run(command, check=True)
    if (cache/'source/app').is_dir():
        shutil.copy2(Path(__file__), cache/'source/app/run.py')
    output.mkdir(parents=True, exist_ok=True)
    publish(cache, output, datasets, args.warmup, args.jobs, args.max_points)
    print(f'Results saved: {output}', flush=True)


if __name__ == '__main__':
    main()
