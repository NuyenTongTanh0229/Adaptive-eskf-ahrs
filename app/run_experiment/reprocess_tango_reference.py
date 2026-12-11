#!/usr/bin/env python3
"""Re-register diagnostic Tango reference without rerunning/changing filters."""
from pathlib import Path
import argparse
import json
import shutil
import sys
import hashlib
from datetime import datetime, timezone
import numpy as np
from run_compare import load_oxiod, mount_reference, export_tables, REPO
from comparison_metrics import normalize, align_heading, errors, rmse
from comparison_plots import make_report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(); base = args.input.resolve(); out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    for dataset in ('broad', 'oxiod'):
        for sub in ('erf', 'vqf', 'scores', 'metrics', 'logs', 'calibration'):
            shutil.copytree(base/dataset/sub, out/dataset/sub)
    for file in ('fusion.conf', 'fusion_replay', 'vqf_online.so'):
        shutil.copy2(base/file, out/file)
    shutil.copytree(base/'source', out/'source')
    for rel in ('app_oxiod/dataset.py', 'app_oxiod/test_reference_alignment.py',
                'app_oxiod/README.md', 'common/comparison_plots.py',
                'plot_all_results.py', 'reprocess_tango_reference.py'):
        dest = out/'source/app/run_experiment'/rel
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(Path(__file__).parent/rel, dest)
    rows = json.loads((base/'summary.json').read_text())
    settings = json.loads((base/'settings.json').read_text())
    warmup = settings['warmup_seconds']; paired = []
    for row in rows:
        if row['reference_kind'] != 'Tango pose (diagnostic)': continue
        name = row['trial']; previous = {a: dict(row[a]) for a in ('erf', 'vqf')}
        data = load_oxiod(Path(row['source']), REPO/'data/Oxford Inertial Odometry Dataset')
        reference, alignment = mount_reference(data, warmup)
        with np.load(base/'oxiod/scores'/(name+'.npz')) as s:
            mask = s['evaluation_mask'].copy(); valid = s['valid_reference_mask'].copy()
            np.testing.assert_array_equal(valid, data['valid'])
            np.testing.assert_array_equal(s['time_s'], data['time'])
        estimated = {}; metric = {}; error = {}
        for a in ('erf', 'vqf'):
            raw = np.loadtxt(base/'oxiod'/a/(name+'.csv'), delimiter=',', skiprows=1, usecols=(1, 2, 3, 4))
            estimated[a], alignment[a+'_heading_offset_deg'] = align_heading(
                normalize(raw), reference, data['time'], valid, warmup)
            error[a] = errors(estimated[a], reference); metric[a] = rmse(error[a], mask)
        row.update(alignment=alignment, erf=metric['erf'], vqf=metric['vqf'],
                   scoring_status='diagnostic: phone-gravity prefix registration; independent timing/yaw unverified')
        np.savez_compressed(out/'oxiod/scores'/(name+'.npz'), time_s=data['time'],
            reference=reference.astype('float32'), erf=estimated['erf'].astype('float32'),
            vqf=estimated['vqf'].astype('float32'), erf_errors_deg=error['erf'].astype('float32'),
            vqf_errors_deg=error['vqf'].astype('float32'), evaluation_mask=mask, valid_reference_mask=valid)
        (out/'oxiod/metrics'/(name+'.json')).write_text(json.dumps(row, indent=2)+'\n')
        paired.append({'trial': name, 'before': previous, 'after': metric, 'registration': alignment})
        print(f'{name}: tilt ERF {previous["erf"]["tilt_rmse_deg"]:.3f} -> {metric["erf"]["tilt_rmse_deg"]:.3f}', flush=True)
    settings.update(reference_reprocessed_utc=datetime.now(timezone.utc).isoformat(),
        original_replay=str(base), original_replay_command=settings['command'], command=sys.argv,
        tango_registration='Prefix-only phone-gravity / Tango world-up registration; diagnostic only')
    (out/'settings.json').write_text(json.dumps(settings, indent=2)+'\n')
    (out/'failures.json').write_text('[]\n')
    export_tables(out, rows)
    for dataset in ('broad', 'oxiod'): export_tables(out/dataset, [r for r in rows if r['dataset'] == dataset])
    make_report(out, rows, settings)
    (out/'tango_reference_before_after.json').write_text(json.dumps(paired, indent=2)+'\n')
    sha = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
    for row in rows:
        dataset, name = row['dataset'], row['trial']
        for a in ('erf', 'vqf'):
            assert sha(base/dataset/a/(name+'.csv')) == sha(out/dataset/a/(name+'.csv'))
        if row['reference_kind'] != 'Tango pose (diagnostic)':
            assert sha(base/dataset/'scores'/(name+'.npz')) == sha(out/dataset/'scores'/(name+'.npz'))
    validation = {'records': len(rows), 'tango_reference_reprocessed': len(paired),
        'raw_erf_vqf_csv_bit_identical': len(rows), 'non_tango_scores_bit_identical': len(rows)-len(paired),
        'filters_rerun': False, 'mount_uses_prefix_only': True,
        'reference_is_independent_ground_truth': False,
        'note': 'Tango phone-gravity registration fixes gross frame mismatch; timing/yaw remain unverified.'}
    (out/'reference_validation.json').write_text(json.dumps(validation, indent=2)+'\n')
    print(json.dumps(validation, indent=2), flush=True)


if __name__ == '__main__':
    main()
