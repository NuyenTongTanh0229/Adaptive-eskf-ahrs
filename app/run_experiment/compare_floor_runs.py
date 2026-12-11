#!/usr/bin/env python3
"""Paired comparison of two complete runs differing only in ERF noise floors."""
import argparse
import csv
import json
from pathlib import Path
import sys
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent/'common'))
from comparison_metrics import METRICS
from report import plt, PdfPages, summary_page

LABELS = ('Total orientation', 'Heading', 'Tilt')
FLOORS = ('ekf.gyro_floor', 'ekf.accel_floor', 'ekf.mag_floor')


def config(path):
    result = {}
    for line in path.read_text().splitlines():
        line = line.split('#', 1)[0].strip()
        if '=' in line:
            key, value = line.split('=', 1)
            result[key.strip()] = value.strip()
    return result


def group(row):
    if row['dataset'] == 'broad': return 'BROAD'
    return 'Oxford / Vicon' if row['reference_kind'] == 'Vicon' else 'Oxford / Tango (diagnostic)'


def summarize(pairs):
    answer = {'recordings': len(pairs), 'samples': sum(a['samples'] for a, _ in pairs)}
    for metric in METRICS:
        old = np.array([a['erf'][metric] for a, _ in pairs])
        new = np.array([b['erf'][metric] for _, b in pairs])
        weights = np.array([a['scoring_samples'] for a, _ in pairs])
        before, after = float(old.mean()), float(new.mean())
        answer[metric] = {'before': before, 'after': after,
            'vqf': float(np.mean([a['vqf'][metric] for a, _ in pairs])),
            'delta_deg': after-before, 'improvement_percent': 100*(before-after)/before,
            'improved_records': int((new < old-1e-6).sum()),
            'worse_records': int((new > old+1e-6).sum()),
            'tied_records': int((np.abs(new-old) <= 1e-6).sum()),
            'pooled_before': float(np.sqrt(np.average(old**2, weights=weights))),
            'pooled_after': float(np.sqrt(np.average(new**2, weights=weights)))}
    return answer


def chart(labels, summaries, title, factor):
    fig, axes = plt.subplots(1, 3, figsize=(16, max(4.8, .65*len(labels)+2)), sharey=True)
    y = np.arange(len(labels))
    for ax, metric, title_part in zip(axes, METRICS, LABELS):
        for key, label, color, offset in (
                ('before', 'ERF original floor', '#78828c', -.25),
                ('after', f'ERF floor x{factor:g}', '#e87518', 0),
                ('vqf', 'VQF (unchanged)', '#1976d2', .25)):
            values = [row[metric][key] for row in summaries]
            ax.barh(y+offset, values, height=.22, color=color, label=label)
            for yi, value in zip(y+offset, values):
                ax.text(value, yi, f' {value:.3f}', va='center', fontsize=8)
        ax.set_title(title_part, weight='bold')
        ax.set_xlabel('RMSE (degrees) - lower is better')
        ax.grid(axis='x', alpha=.2); ax.set_axisbelow(True); ax.margins(x=.22)
        ax.spines[['top', 'right']].set_visible(False)
    axes[0].set_yticks(y, labels); axes[0].invert_yaxis()
    handles, names = axes[0].get_legend_handles_labels()
    fig.legend(handles, names, loc='upper center', bbox_to_anchor=(.5, .91), ncol=3, frameon=False)
    fig.suptitle(title, y=.98, weight='bold', fontsize=16, color='#18354a')
    fig.text(.02, .025, 'Mean of per-record RMSE after 30 s. Same inputs/binary/evaluation masks. Oxford uses prefix alignment. Descriptive fixed-floor experiment.', fontsize=9)
    fig.tight_layout(rect=(0, .10, 1, .85))
    return fig


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--baseline', type=Path, required=True)
    p.add_argument('--candidate', type=Path, required=True)
    args = p.parse_args()
    baseline, candidate = args.baseline.resolve(), args.candidate.resolve()
    a_settings = json.loads((baseline/'settings.json').read_text())
    b_settings = json.loads((candidate/'settings.json').read_text())
    for key in ('erf_binary_sha256', 'vqf_revision', 'vqf', 'warmup_seconds', 'same_magnetic_freshness'):
        assert a_settings[key] == b_settings[key], f'incompatible experiment setting: {key}'
    a_config, b_config = config(baseline/'fusion.conf'), config(candidate/'fusion.conf')
    assert a_config.keys() == b_config.keys()
    assert {k for k in a_config if a_config[k] != b_config[k]} == set(FLOORS)
    factor = float(b_config[FLOORS[0]])/float(a_config[FLOORS[0]])
    assert np.isfinite(factor) and factor > 0 and factor != 1, 'expected a positive floor scale different from baseline'
    for key in FLOORS:
        assert np.isclose(float(b_config[key]), factor*float(a_config[key]), rtol=1e-12, atol=0)
    old = {(r['dataset'], r['trial']): r for r in json.loads((baseline/'summary.json').read_text())}
    new = {(r['dataset'], r['trial']): r for r in json.loads((candidate/'summary.json').read_text())}
    assert old.keys() == new.keys(), 'record set mismatch'
    pairs = []
    for key, a in old.items():
        b = new[key]
        assert a['status'] == b['status'] == 'scored'
        assert a['samples'] == b['samples'] and a['scoring_samples'] == b['scoring_samples']
        for metric in METRICS:
            assert abs(a['vqf'][metric]-b['vqf'][metric]) < 1e-10, 'VQF control changed'
        with np.load(baseline/key[0]/'scores'/(key[1]+'.npz')) as x, \
                np.load(candidate/key[0]/'scores'/(key[1]+'.npz')) as y:
            np.testing.assert_array_equal(x['evaluation_mask'], y['evaluation_mask'])
            np.testing.assert_array_equal(x['reference'], y['reference'])
        pairs.append((a, b))
    names = sorted({group(a) for a, _ in pairs})
    summaries = {name: summarize([(a, b) for a, b in pairs if group(a) == name]) for name in names}
    output = candidate/'floor_comparison'; output.mkdir(exist_ok=True)
    report = {'baseline': str(baseline), 'candidate': str(candidate), 'records': len(pairs), 'factor': factor,
              'floors': {k: {'before': float(a_config[k]), 'after': float(b_config[k])} for k in FLOORS},
              'controls': 'Only three floors changed; same executable, samples, masks, reference; VQF metrics identical',
              'groups': summaries}
    (output/'comparison.json').write_text(json.dumps(report, indent=2)+'\n')
    with (output/'paired_trials.csv').open('w', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['dataset', 'trial', 'group']+[f'{m}_{s}' for m in METRICS for s in ('before', 'after', 'delta')])
        for a, b in pairs:
            writer.writerow([a['dataset'], a['trial'], group(a)]+
                            [v for m in METRICS for v in (a['erf'][m], b['erf'][m], b['erf'][m]-a['erf'][m])])
    principal = [name for name in names if 'diagnostic' not in name]
    with PdfPages(output/'report.pdf') as pdf:
        table = [[name, f'{summaries[name][METRICS[0]]["before"]:.6f}',
                  f'{summaries[name][METRICS[0]]["after"]:.6f}',
                  f'{summaries[name][METRICS[0]]["improvement_percent"]:+.2f}%'] for name in principal]
        summary_page(pdf, f'Noise floor experiment: x{factor:g}', [
            f'All three ERF noise variances/floors multiplied by {factor:g}; other settings unchanged.',
            *[f'{k}: {a_config[k]} -> {b_config[k]}' for k in FLOORS],
            f'Paired records: {len(pairs)}. Same executable, fresh state for every recording.',
            'Reference, evaluation masks and VQF control metrics verified unchanged for every record.',
            'Floors also initialize noise variances when no learned calibration is loaded.',
            'BROAD: no reference alignment. Oxford/Vicon: prefix mounting/yaw alignment; score after 30 s.',
            'Tango is diagnostic only and excluded from the principal comparison.',
            'Positive improvement means lower error. These are descriptive results on the evaluated datasets.'],
            ('Dataset', 'Original RMSE', 'Changed floor', 'Improvement'), table)
        plots = [('error_before_after', principal, [summaries[n] for n in principal], f'Noise floor x{factor:g}: before vs after')]
        oxford = [(a, b) for a, b in pairs if a['dataset']=='oxiod' and a['reference_kind']=='Vicon']
        categories = sorted({a['category'] for a, _ in oxford})
        plots.append(('oxford_categories', categories,
                      [summarize([(a, b) for a, b in oxford if a['category']==name]) for name in categories],
                      'OxIOD / Vicon: effect by category'))
        diagnostic = [name for name in names if 'diagnostic' in name]
        if diagnostic:
            plots.append(('tango_diagnostic', diagnostic, [summaries[n] for n in diagnostic], 'Tango: diagnostic only'))
        for filename, labels, values, title in plots:
            fig = chart(labels, values, title, factor)
            fig.savefig(output/(filename+'.png'), dpi=170, bbox_inches='tight')
            fig.savefig(output/(filename+'.svg'), bbox_inches='tight')
            pdf.savefig(fig, bbox_inches='tight'); plt.close(fig)
    lines = [f'# Noise floor x{factor:g}: paired before/after experiment', '',
             'See `error_before_after.png`, `report.pdf`, `comparison.json`, and `paired_trials.csv`.', '',
             '| Dataset | Before (deg) | After (deg) | Improvement | Better/worse/tied records |',
             '|---|---:|---:|---:|---|']
    for name in names:
        row = summaries[name][METRICS[0]]
        lines.append(f'| {name} | {row["before"]:.6f} | {row["after"]:.6f} | {row["improvement_percent"]:+.2f}% | '
                     f'{row["improved_records"]}/{row["worse_records"]}/{row["tied_records"]} |')
    lines += ['', 'Mean per-record quaternion total RMSE after 30 s; lower is better. Positive improvement means lower error.',
              'BROAD is absolute ENU; Oxford/Vicon uses first-30-second mounting and yaw calibration, excluded from scoring.',
              'Tango scores are diagnostic because phone/reference timing and coordinates are unverified.',
              f'All three floor values were multiplied by {factor:g}. They are variances and also initial noise seeds.',
              'The original configuration remains a separate baseline. No other settings or algorithms changed.',
              'Per-record masks/reference are exactly equal and VQF metrics are unchanged to 1e-10 degrees.', '']
    (output/'README.md').write_text('\n'.join(lines))
    print(json.dumps(report, indent=2), flush=True)


if __name__ == '__main__':
    main()
