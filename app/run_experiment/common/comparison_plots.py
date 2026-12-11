"""Horizontal orientation-error comparisons, including explicit scoring scope."""
import csv
import json
from pathlib import Path
import numpy as np
from comparison_metrics import METRICS
from report import plt, PdfPages, summary_page

COLORS = ('#e87518', '#1976d2')
LABELS = ('Total orientation', 'Heading', 'Tilt')


def aggregate(rows):
    result = {'records': len(rows), 'samples': sum(r['samples'] for r in rows),
              'scoring_samples': sum(r['scoring_samples'] for r in rows)}
    for algorithm in ('erf', 'vqf'):
        result[algorithm] = {m: float(np.mean([r[algorithm][m] for r in rows])) for m in METRICS}
        result[algorithm+'_pooled'] = {
            m: float(np.sqrt(sum(r[algorithm][m]**2*r['scoring_samples'] for r in rows)/result['scoring_samples']))
            for m in METRICS}
    return result


def bars(labels, rows, title, note):
    fig, axes = plt.subplots(1, 3, figsize=(16, max(4.8, .42*len(labels)+2.2)), sharey=True)
    y = np.arange(len(rows))
    for ax, metric, label in zip(axes, METRICS, LABELS):
        for algorithm, color, offset, name in zip(('erf', 'vqf'), COLORS, (-.18, .18), ('ERF', 'VQF online')):
            values = np.array([r[algorithm][metric] for r in rows])
            ax.barh(y+offset, values, height=.33, color=color, label=name)
            for yi, value in zip(y+offset, values):
                ax.text(value, yi, f' {value:.2f}', va='center', fontsize=8)
        ax.set_title(label, fontsize=12, weight='bold')
        ax.set_xlabel('RMSE (degrees) - lower is better')
        ax.grid(axis='x', alpha=.2)
        ax.set_axisbelow(True)
        ax.margins(x=.2)
        ax.spines[['top', 'right']].set_visible(False)
    axes[0].set_yticks(y, labels)
    axes[0].invert_yaxis()
    handles, names = axes[-1].get_legend_handles_labels()
    fig.legend(handles, names, loc='upper center', bbox_to_anchor=(.5, .91),
               ncol=2, frameon=False, fontsize=10)
    fig.suptitle(title, fontsize=16, weight='bold', color='#18354a', y=.97)
    fig.text(.02, .025, note, fontsize=9, color='#526675', wrap=True)
    fig.tight_layout(rect=(0, .10, 1, .90))
    return fig


def save_figure(fig, stem, pdf, also=None):
    fig.savefig(stem.with_suffix('.png'), dpi=170, bbox_inches='tight')
    fig.savefig(stem.with_suffix('.svg'), bbox_inches='tight')
    pdf.savefig(fig, bbox_inches='tight')
    if also is not None:
        also.savefig(fig, bbox_inches='tight')
    plt.close(fig)


def make_report(output, rows, settings):
    output = Path(output)
    plots = output/'plots'; plots.mkdir(exist_ok=True)
    scored = [r for r in rows if r['status'] == 'scored']
    groups = [
        ('BROAD - absolute ENU', [r for r in scored if r['dataset'] == 'broad']),
        ('OxIOD - Vicon, prefix aligned', [r for r in scored if r['dataset'] == 'oxiod' and r['reference_kind'] == 'Vicon']),
    ]
    groups = [(name, subset) for name, subset in groups if subset]
    summaries = [{'group': name, **aggregate(subset)} for name, subset in groups]
    (output/'dataset_summary.json').write_text(json.dumps(summaries, indent=2)+'\n')
    with (output/'dataset_summary.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['group', 'records', 'samples', 'scoring_samples']+
                        [f'{a}_{m}' for a in ('erf', 'vqf', 'erf_pooled', 'vqf_pooled') for m in METRICS])
        for row in summaries:
            writer.writerow([row[k] for k in ('group', 'records', 'samples', 'scoring_samples')]+
                            [row[a][m] for a in ('erf', 'vqf', 'erf_pooled', 'vqf_pooled') for m in METRICS])
    with PdfPages(output/'comparison.pdf') as pdf, \
            PdfPages(output/'broad/report.pdf') as broad_pdf, \
            PdfPages(output/'oxiod/report.pdf') as oxiod_pdf:
        summary_page(pdf, 'ERF vs VQF - two datasets', [
            f'Completed recordings: {len(rows)} | Sensor samples: {sum(r["samples"] for r in rows):,}',
            f'Scored recordings: {len(scored)} | Evaluation starts at {settings["warmup_seconds"]:g} s.',
            'ERF: current BROAD ENU profile, no parameter search. VQF: online causal 9D defaults (tauAcc=3, tauMag=9).',
            'Both filters receive the same sensor vectors and fresh-magnetometer events; VQF magTs is measured from those events.',
            'BROAD: original sampling rate; valid optical movement samples; no reference alignment.',
            'OxIOD/Vicon: synchronized 100 Hz rows; marker-to-IMU rotation fitted on first 30 s; one heading offset per filter from seconds 25-30.',
            'No ground truth is fed to either estimator. OxIOD calibration samples are excluded from evaluation.',
            'Charts: arithmetic mean of per-record RMSE. Sample-pooled RMSE is separately retained in dataset_summary.csv.',
            'BROAD absolute errors and OxIOD prefix-aligned errors describe different protocols; do not pool them into one score.'])
        for dataset, target_pdf in (('broad', broad_pdf), ('oxiod', oxiod_pdf)):
            principal = [r for r in summaries if r['group'].startswith('BROAD' if dataset == 'broad' else 'OxIOD - Vicon')]
            table = [[label, f'{principal[0]["erf"][metric]:.6f}', f'{principal[0]["vqf"][metric]:.6f}']
                     for label, metric in zip(LABELS, METRICS)] if principal else []
            summary_page(target_pdf, 'BROAD: ERF vs VQF' if dataset == 'broad' else 'OxIOD: ERF vs VQF', [
                f'Recordings processed: {sum(r["dataset"] == dataset for r in rows)}.',
                'Values: mean per-record RMSE after 30 s, degrees.',
                'BROAD: valid optical movement samples; absolute ENU, no fitted alignment.' if dataset == 'broad' else
                'Headline: Vicon only, fixed mounting/yaw calibration on first 30 s; scoring strictly after calibration.',
                'Same sensor sequence, fresh state per recording; causal VQF defaults; current ERF profile.',
                'Only paired Vicon recordings are included; Tango is excluded.' if dataset == 'oxiod' else
                'No reference data is supplied to either filter.'], ('Metric', 'ERF', 'VQF'), table)
        headline = [r for r in summaries if 'Tango' not in r['group']]
        if headline:
            fig = bars([r['group']+f'\n{r["records"]} recordings' for r in headline], headline,
                       'Orientation error: ERF vs VQF',
                       'Mean per-record RMSE after 30 s. BROAD: no alignment. OxIOD: prefix alignment; Vicon only. Tango is excluded.')
            save_figure(fig, plots/'error_comparison', pdf)
        diagnostic = [r for r in summaries if 'Tango' in r['group']]
        if diagnostic:
            fig = bars([r['group']+f'\n{r["records"]} recordings' for r in diagnostic], diagnostic,
                       'OxIOD / Tango - diagnostic only',
                       'Unverified phone/Tango time and coordinate alignment. Excluded from the principal accuracy comparison.')
            save_figure(fig, plots/'oxiod_tango_diagnostic_summary', pdf, oxiod_pdf)
        vicon = [r for r in scored if r['dataset'] == 'oxiod' and r['reference_kind'] == 'Vicon']
        categories = sorted({r['category'] for r in vicon})
        if categories:
            subsets = [[r for r in vicon if r['category'] == name] for name in categories]
            fig = bars([f'{name} ({len(subset)})' for name, subset in zip(categories, subsets)],
                       [aggregate(subset) for subset in subsets], 'OxIOD / Vicon: error by category',
                       'Fixed mounting/yaw calibration uses first 30 s only. Evaluation uses all valid later samples; no tuning on scored data.')
            save_figure(fig, plots/'oxiod_categories', pdf, oxiod_pdf)
        for name, subset in groups:
            slug = 'broad' if subset[0]['dataset'] == 'broad' else ('oxiod_vicon' if subset[0]['reference_kind'] == 'Vicon' else 'oxiod_tango_diagnostic')
            for start in range(0, len(subset), 20):
                part = subset[start:start+20]
                labels = [r['trial'].replace('__syn__', '/').replace('__', '/') for r in part]
                if slug == 'broad': labels = [r['trial'] for r in part]
                fig = bars(labels, part, f'{name} - recordings {start+1}-{start+len(part)}',
                           'Per-record RMSE (degrees), after calibration/warmup. Orange: ERF; blue: VQF online.')
                save_figure(fig, plots/f'{slug}_{start//20+1:02d}', pdf,
                            broad_pdf if slug == 'broad' else oxiod_pdf)
    lines = ['# ERF vs VQF: BROAD and Oxford Inertial Odometry', '',
             'Start with `comparison.pdf` or `plots/error_comparison.png`.', '',
             '| Dataset / evaluation protocol | Records | ERF total RMSE (deg) | VQF total RMSE (deg) |',
             '|---|---:|---:|---:|']
    for row in summaries:
        lines.append(f'| {row["group"]} | {row["records"]} | {row["erf"][METRICS[0]]:.6f} | {row["vqf"][METRICS[0]]:.6f} |')
    lines += ['', '## Evaluation', '',
              '- Chart values are arithmetic means of per-record quaternion RMSE, not Euler-angle differences.',
              '- Total, heading and tilt errors are retained separately. Sample-pooled RMSE is also in `dataset_summary.csv`.',
              '- BROAD: original sensor axes/rate, acceleration converted from m/s^2 to g for ERF; valid optical movement samples after 30 s; no fitted alignment.',
              '- OxIOD/Vicon: unique synchronized recordings (raw/syn duplicates and the separate duplicate test folder are not counted twice). 100 Hz is reconstructed from row indices because CSV epoch timestamps have lost precision; N/100 matches the included XLSX durations.',
              '- iOS: specific force = -(gravity + user_acc), gyro rad/s, mag microtesla. Android: acceleration columns 1:4 divided by 9.81, gyro 4:7, mag 7:10.',
              '- OxIOD/Vicon mounting is a constant marker<-IMU rotation identified from angular velocities in the first 30 s. One yaw offset per estimator uses only seconds 25-30. Evaluation uses later samples. These are prefix-aligned errors, not absolute magnetic-heading accuracy.',
              '- ERF and VQF start fresh on every recording, see identical sensor vectors and mag freshness, and never receive reference orientation/bias. No parameter optimization was performed.',
              '- VQF is the local C++ source revision in `settings.json`, online defaults. Its magnetic update period follows the observed median fresh-sample interval.',
              '', '## Files', '',
              '- `comparison.pdf`, `plots/*.png` and `plots/*.svg`: horizontal comparisons.',
              '- `broad/report.pdf` and `oxiod/report.pdf`: separate dataset reports.',
              '- `summary.csv/json`: per-record errors and flags; `dataset_summary.csv/json`: aggregates.',
              '- `broad/` and `oxiod/`: ERF/VQF raw output CSV, logs, independent calibration files, metrics and compressed evaluated trajectories/error series in `scores/*.npz`.',
              '- `source/`, `fusion_replay`, `fusion.conf`, `vqf_online.so`, `settings.json`: source/binary/config snapshot and provenance.',
              '- `failures.json`: any records that could not run. `status=ran_unscored` retains estimator results when mounting calibration is unobservable.',
              '', 'Reproduce from the repository:', '', '```bash',
              '/usr/bin/python3 -B app/run_experiment/run_compare.py --output results/new_comparison --jobs 2', '```', '']
    (output/'README.md').write_text('\n'.join(lines))
