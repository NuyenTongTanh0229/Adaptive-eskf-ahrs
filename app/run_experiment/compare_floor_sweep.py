#!/usr/bin/env python3
"""Compare gradual fixed floor reductions with an unchanged baseline."""
import argparse
import csv
import json
from itertools import cycle
from pathlib import Path
import subprocess
import sys
import numpy as np

APP = Path(__file__).resolve().parent
sys.path.insert(0, str(APP/'common'))
from comparison_metrics import METRICS
from report import plt, PdfPages, summary_page

GROUPS = ('BROAD', 'Oxford / Vicon')
LABELS = ('Total orientation', 'Heading', 'Tilt')
COLORS = ('#e87518', '#b83f47', '#8458a6', '#168778', '#b68b1b', '#4e65a3')


def save(fig, output, name, pdf):
    for extension in ('png', 'svg'):
        fig.savefig(output/(name+'.'+extension), dpi=170, bbox_inches='tight')
    pdf.savefig(fig, bbox_inches='tight'); plt.close(fig)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--baseline', type=Path, required=True)
    p.add_argument('--candidate', type=Path, action='append', required=True)
    p.add_argument('--output', type=Path, required=True)
    args = p.parse_args()
    output = args.output.resolve(); output.mkdir(parents=True, exist_ok=False)
    reports = []
    for candidate in args.candidate:
        process = subprocess.run([sys.executable, '-B', str(APP/'compare_floor_runs.py'),
                                  '--baseline', str(args.baseline), '--candidate', str(candidate)],
                                 capture_output=True, text=True)
        (output/(candidate.name+'.log')).write_text(process.stdout+process.stderr)
        if process.returncode:
            raise RuntimeError(f'paired validation failed for {candidate}: {process.stderr}')
        reports.append(json.loads((candidate/'floor_comparison/comparison.json').read_text()))
    reports.sort(key=lambda r: -r['factor'])
    result = {'baseline': str(args.baseline.resolve()), 'experiments': reports,
              'protocol': 'All three variance floors scaled together; other parameters and executable fixed; 199 matched records per run',
              'interpretation': 'Mean per-record RMSE after 30 s. Positive change means worse. Oxford/Vicon uses prefix alignment. Tango is diagnostic only.'}
    (output/'results.json').write_text(json.dumps(result, indent=2)+'\n')
    columns = ['group', 'factor', 'metric', 'rmse_deg', 'delta_deg', 'change_percent', 'better_records', 'worse_records']
    table_rows = []
    with (output/'summary.csv').open('w', newline='') as stream:
        writer = csv.writer(stream); writer.writerow(columns)
        for group in GROUPS:
            baseline = reports[0]['groups'][group]
            for metric in METRICS:
                writer.writerow([group, 1, metric, baseline[metric]['before'], 0, 0, '', ''])
                for report in reports:
                    row = report['groups'][group][metric]
                    writer.writerow([group, report['factor'], metric, row['after'], row['delta_deg'],
                                     -row['improvement_percent'], row['improved_records'], row['worse_records']])
            table_rows.append([group, f'{baseline[METRICS[0]]["before"]:.6f}']+
                              [f'{r["groups"][group][METRICS[0]]["after"]:.6f}' for r in reports])
    with PdfPages(output/'report.pdf') as pdf:
        summary_page(pdf, 'Gradual noise floor reductions', [
            'Original floor values: gyro=0.001, accel=0.04, mag=0.1 (variances).',
            *[f'Factor {r["factor"]:g}: '+', '.join(f'{key}={value["after"]:g}' for key, value in r['floors'].items()) for r in reports],
            'Each level replays all 199 recordings with fresh calibration and identical inputs.',
            'Only three floor values differ. Same executable, reference, evaluation masks and VQF control verified.',
            'Floors also initialize variances. BROAD is unaligned ENU; Oxford/Vicon uses calibration prefix, excluded from scoring.',
            'Tango runs are retained separately as diagnostic and excluded from this principal comparison.',
            'These are descriptive experiments on the current datasets, not independently validated tuning.'],
            ['Dataset', 'Original']+[f'x{r["factor"]:g}' for r in reports], table_rows)
        fig, axes = plt.subplots(1, 3, figsize=(16, 5), sharey=True)
        y = np.arange(len(GROUPS))
        series = [('Original floor', '#78828c', None)]+[
            (f'Floor x{r["factor"]:g}', color, r) for r, color in zip(reports, cycle(COLORS))]+[
            ('VQF (unchanged)', '#1976d2', 'vqf')]
        height = .75/len(series)
        for ax, metric, label in zip(axes, METRICS, LABELS):
            for i, (name, color, report) in enumerate(series):
                values = [reports[0]['groups'][group][metric]['before' if report is None else 'vqf']
                          if not isinstance(report, dict) else report['groups'][group][metric]['after'] for group in GROUPS]
                positions = y+(i-(len(series)-1)/2)*height
                ax.barh(positions, values, height=height*.9, color=color, label=name)
                for yi, value in zip(positions, values):
                    ax.text(value, yi, f' {value:.3f}', fontsize=8, va='center')
            ax.set_title(label, weight='bold'); ax.set_xlabel('RMSE (degrees) - lower is better')
            ax.grid(axis='x', alpha=.2); ax.set_axisbelow(True); ax.margins(x=.2)
            ax.spines[['top', 'right']].set_visible(False)
        axes[0].set_yticks(y, GROUPS); axes[0].invert_yaxis()
        handles, names = axes[0].get_legend_handles_labels()
        fig.legend(handles, names, loc='upper center', bbox_to_anchor=(.5, .91), ncol=len(series), frameon=False)
        fig.suptitle('Gradual noise floor reduction: RMSE comparison', weight='bold', fontsize=16, y=.99)
        fig.text(.02, .025, 'Mean per-record RMSE after 30 s. Same binary/input/masks; Oxford prefix-aligned. No change to VQF.', fontsize=9)
        fig.tight_layout(rect=(0, .10, 1, .84)); save(fig, output, 'rmse_comparison', pdf)
        fig, axes = plt.subplots(1, 3, figsize=(16, 5), sharey=True)
        height = .65/len(reports)
        for ax, metric, label in zip(axes, METRICS, LABELS):
            for i, (report, color) in enumerate(zip(reports, cycle(COLORS))):
                values = [-report['groups'][group][metric]['improvement_percent'] for group in GROUPS]
                positions = y+(i-(len(reports)-1)/2)*height
                ax.barh(positions, values, height=height*.9, color=color, label=f'Floor x{report["factor"]:g}')
                for yi, value in zip(positions, values):
                    ax.annotate(f'{value:+.3f}%', (value, yi), xytext=(4 if value>=0 else -4, 0),
                                textcoords='offset points', va='center', ha='left' if value>=0 else 'right', fontsize=9)
            ax.axvline(0, color='#303840', linewidth=1)
            ax.set_title(label, weight='bold'); ax.set_xlabel('RMSE change (%) - positive = worse')
            ax.grid(axis='x', alpha=.2); ax.set_axisbelow(True); ax.margins(x=.35)
            ax.spines[['top', 'right']].set_visible(False)
        axes[0].set_yticks(y, GROUPS); axes[0].invert_yaxis()
        handles, names = axes[0].get_legend_handles_labels()
        fig.legend(handles, names, loc='upper center', bbox_to_anchor=(.5, .91), ncol=len(reports), frameon=False)
        fig.suptitle('Change relative to original noise floors', weight='bold', fontsize=16, y=.99)
        fig.text(.02, .025, 'Zero = original result. Negative = lower RMSE; positive = higher RMSE. Same per-record weighting.', fontsize=9)
        fig.tight_layout(rect=(0, .10, 1, .84)); save(fig, output, 'relative_change', pdf)
    lines = ['# Gradual noise floor reduction', '', 'See `report.pdf`, `rmse_comparison.png`, `relative_change.png` and `summary.csv`.', '',
             '| Dataset | Original RMSE (deg) | '+ ' | '.join(f'Floor x{r["factor"]:g}' for r in reports)+' |',
             '|---|---:|'+ '|'.join('---:' for _ in reports)+'|']
    lines += ['| '+' | '.join(row)+' |' for row in table_rows]
    lines += ['', 'All factors are relative to the original profile. Gyro, accel and mag variance floors are scaled together.',
              'Each candidate includes all 199 recordings with fresh state. Paired scoring samples/reference and VQF controls were verified unchanged.',
              'Scores are mean per-record quaternion total RMSE after 30 s. Oxford/Vicon uses prefix alignment; Tango is diagnostic and excluded here.',
              'The original active configuration remains unchanged; candidate profiles are separate files.', '']
    (output/'README.md').write_text('\n'.join(lines))
    print(json.dumps({'rows': table_rows, 'output': str(output)}, indent=2), flush=True)


if __name__ == '__main__':
    main()
