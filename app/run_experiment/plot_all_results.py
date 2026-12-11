#!/usr/bin/env python3
"""Plot every saved ERF/VQF/reference trajectory and export complete error tables.

Run after run_compare.py. This postprocessing never feeds reference to a filter
and never changes the reference, trajectory, alignment, or evaluation mask.
"""
import os
os.environ.setdefault('MPLCONFIGDIR', '/tmp/erf-matplotlib')
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
from pathlib import Path
import argparse
import csv
import hashlib
import html
import json
import multiprocessing
import shutil
import subprocess
import sys
from concurrent.futures import ProcessPoolExecutor, as_completed
import numpy as np

COMMON = Path(__file__).resolve().parent/'common'
sys.path.insert(0, str(COMMON))
from comparison_metrics import METRICS, errors, rmse
from report import euler, plt, PdfPages

ANGLE_NAMES = ('Roll', 'Pitch', 'Heading (yaw)')
COLORS = {'reference': '#242424', 'erf': '#df6b19', 'vqf': '#1976d2'}


def group(row):
    return 'broad' if row['dataset'] == 'broad' else (
        'oxiod_vicon' if row['reference_kind'] == 'Vicon' else 'oxiod_tango_diagnostic')


def save_record(task):
    directory, row, max_points, warmup = task
    output = Path(directory)
    folder = output/row['dataset']/'plots'/row['trial']
    folder.mkdir(parents=True, exist_ok=True)
    with np.load(output/row['dataset']/'scores'/(row['trial']+'.npz')) as data:
        time = data['time_s']
        valid = data['valid_reference_mask'].astype(bool)
        mask = data['evaluation_mask'].astype(bool)
        quats = {key: data[key].astype(float) for key in ('reference', 'erf', 'vqf')}
        physical_errors = {key: data[key+'_errors_deg'].astype(float) for key in ('erf', 'vqf')}
    assert len(time) == row['samples'] and int(mask.sum()) == row['scoring_samples']
    assert np.all(valid[mask]) and not np.any(mask & (time < warmup))
    angles = {}
    for key, q in quats.items():
        good = valid if key == 'reference' else np.ones(len(time), bool)
        assert np.isfinite(q[good]).all() and np.all(np.linalg.norm(q[good], axis=1) > 0)
        q[good] /= np.linalg.norm(q[good], axis=1)[:, None]
        q[~good] = np.nan
        angles[key] = euler(q)
    details = {'dataset': row['dataset'], 'trial': row['trial'], 'category': row['category'],
               'group': group(row), 'samples': len(time), 'scoring_samples': int(mask.sum())}
    for key in ('erf', 'vqf'):
        metric = rmse(errors(quats[key], quats['reference']), mask)
        np.testing.assert_allclose([metric[m] for m in METRICS], [row[key][m] for m in METRICS], atol=3e-4, rtol=1e-5)
        difference = (angles[key]-angles['reference']+180) % 360-180
        euler_rmse = np.sqrt(np.mean(difference[mask]**2, axis=0))
        details.update({key+'_'+m: row[key][m] for m in METRICS})
        details.update({key+'_'+name+'_euler_rmse_deg': float(v) for name, v in zip(('roll', 'pitch', 'yaw'), euler_rmse)})
    stride = max(1, int(np.ceil(len(time)/max_points)))
    boundaries = np.flatnonzero(np.diff(valid.astype(int)) != 0)
    indices = np.unique(np.r_[np.arange(0, len(time), stride), boundaries, boundaries+1, len(time)-1])
    label = row['trial'].replace('__syn__', '/').replace('__', '/')
    registered_tango = 'gravity registration' in row.get('alignment', {}).get('alignment_method', '')
    scope = 'BROAD: absolute ENU; scores use valid movement after 30 s' if row['dataset'] == 'broad' else (
        'OxIOD/Vicon: fixed prefix mount + yaw alignment; score after 30 s' if row['reference_kind'] == 'Vicon' else
        ('OxIOD/Tango: gravity-registered reference; DIAGNOSTIC; timing/yaw unverified' if registered_tango else
         'OxIOD/Tango: DIAGNOSTIC ONLY; unverified timing and mounting'))
    with PdfPages(folder/'comparison.pdf') as pdf:
        fig, axes = plt.subplots(3, 1, figsize=(12, 8), sharex=True, layout='constrained')
        reference_name = 'Tango reference (unverified)' if group(row) == 'oxiod_tango_diagnostic' else 'Ground truth'
        for key, name in (('reference', reference_name), ('vqf', 'VQF'), ('erf', 'ERF')):
            values = angles[key][indices]
            for k, ax in enumerate(axes):
                y = values[:, k].copy()
                y[np.flatnonzero(np.abs(np.diff(y)) > 180)+1] = np.nan
                ax.plot(time[indices], y, label=name, color=COLORS[key],
                        lw=1.1 if key == 'reference' else .8, ls='--' if key == 'reference' else '-', alpha=.88)
        for ax, name in zip(axes, ANGLE_NAMES):
            ax.axvspan(0, min(warmup, time[-1]), color='gray', alpha=.15)
            ax.set_ylabel(name+' (deg)'); ax.grid(alpha=.22)
        axes[0].legend(loc='upper right', ncol=3, fontsize=9)
        axes[-1].set_xlabel('Time (s)')
        fig.suptitle(label+'\n'+scope+'\nEuler ZYX; gray prefix excluded from RMSE; wrap jumps shown as gaps', fontsize=11)
        fig.savefig(folder/'roll_pitch_heading.png', dpi=130)
        pdf.savefig(fig); plt.close(fig)
        fig, axes = plt.subplots(3, 1, figsize=(12, 8), sharex=True, layout='constrained')
        for k, (ax, metric, name) in enumerate(zip(axes, METRICS, ('Total orientation', 'Heading', 'Tilt'))):
            for key in ('erf', 'vqf'):
                y = physical_errors[key][indices, k].copy(); y[~valid[indices]] = np.nan
                ax.plot(time[indices], y, color=COLORS[key], lw=.8,
                        label=f'{key.upper()} | scored RMSE {row[key][metric]:.3f} deg')
            ax.axvspan(0, min(warmup, time[-1]), color='gray', alpha=.15)
            ax.set_ylabel(name+' error (deg)'); ax.grid(alpha=.22); ax.legend(fontsize=9, loc='upper right')
        axes[-1].set_xlabel('Time (s)')
        reference_label = 'Tango reference (unverified)' if group(row) == 'oxiod_tango_diagnostic' else 'ground truth'
        fig.suptitle(label+'\n'+scope+'\nQuaternion errors relative to '+reference_label+'; full-rate scored samples used for RMSE', fontsize=11)
        fig.savefig(folder/'orientation_errors.png', dpi=130)
        pdf.savefig(fig); plt.close(fig)
    (folder/'metrics.json').write_text(json.dumps(details, indent=2)+'\n')
    return details


def write_csv(path, rows):
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0])); writer.writeheader(); writer.writerows(rows)


def merge_pdf(paths, target):
    program = shutil.which('pdfunite')
    if not program:
        raise RuntimeError('pdfunite is required to combine per-record PDFs; individual plots were retained')
    subprocess.run([program, *(str(p) for p in paths), str(target)], check=True, capture_output=True)


def wide_summary_page(pdf, title, lines, columns, rows):
    fig = plt.figure(figsize=(12, 8))
    fig.text(.05, .94, title, fontsize=19, weight='bold', color='#18354a')
    for i, line in enumerate(lines):
        fig.text(.05, .87-.045*i, line, fontsize=10)
    ax = fig.add_axes([.05, .12, .90, .48]); ax.axis('off')
    table = ax.table(cellText=rows, colLabels=columns, cellLoc='center', loc='center',
                     colWidths=[.22, .06, .12, .12, .12, .12, .12, .12])
    table.auto_set_font_size(False); table.set_fontsize(10); table.scale(1, 2)
    for (r, _), cell in table.get_celld().items():
        if r == 0:
            cell.set_facecolor('#18354a'); cell.set_text_props(color='white', weight='bold')
        elif r % 2:
            cell.set_facecolor('#edf3f7')
    pdf.savefig(fig); plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--jobs', type=int, default=3)
    parser.add_argument('--max-points', type=int, default=5000)
    parser.add_argument('--reuse-plots', action='store_true', help='Rebuild tables/index using already rendered record plots')
    args = parser.parse_args()
    if args.jobs < 1 or args.max_points < 100: parser.error('jobs must be positive and max-points >=100')
    output = args.output.resolve()
    rows = json.loads((output/'summary.json').read_text())
    settings = json.loads((output/'settings.json').read_text())
    scored = [r for r in rows if r['status'] == 'scored']
    unscored = [r['trial'] for r in rows if r['status'] != 'scored']
    if unscored: raise RuntimeError('Missing usable aligned reference for: '+', '.join(unscored))
    completed = []
    if args.reuse_plots:
        for row in scored:
            folder = output/row['dataset']/'plots'/row['trial']
            assert all((folder/name).is_file() for name in ('comparison.pdf', 'roll_pitch_heading.png', 'orientation_errors.png', 'metrics.json'))
            cached = json.loads((folder/'metrics.json').read_text())
            assert cached['samples'] == row['samples'] and cached['scoring_samples'] == row['scoring_samples']
            for key in ('erf', 'vqf'):
                for m in METRICS: assert cached[key+'_'+m] == row[key][m]
            completed.append(cached)
    else:
        with ProcessPoolExecutor(max_workers=args.jobs, mp_context=multiprocessing.get_context('spawn')) as pool:
            futures = [pool.submit(save_record, (str(output), r, args.max_points, settings['warmup_seconds'])) for r in scored]
            for future in as_completed(futures):
                completed.append(future.result())
                if len(completed) % 10 == 0 or len(completed) == len(scored):
                    print(f'Plots: {len(completed)}/{len(scored)} records', flush=True)
                (output/'plot_progress.json').write_text(json.dumps({'completed': len(completed), 'total': len(scored)}))
    completed.sort(key=lambda r: (r['dataset'], r['trial']))
    write_csv(output/'all_error_metrics.csv', completed)
    metrics = [key for key in completed[0] if key.startswith(('erf_', 'vqf_'))]
    totals = []
    for name in ('broad', 'oxiod_vicon', 'oxiod_tango_diagnostic'):
        selected = [r for r in completed if r['group'] == name]
        if not selected: continue
        totals.append({'group': name, 'records': len(selected),
                       **{m: float(np.mean([r[m] for r in selected])) for m in metrics}})
    write_csv(output/'error_totals.csv', totals)
    (output/'error_totals.json').write_text(json.dumps(totals, indent=2)+'\n')
    categories = []
    for name, category in sorted({(r['group'], r['category']) for r in completed}):
        selected = [r for r in completed if r['group'] == name and r['category'] == category]
        categories.append({'group': name, 'category': category, 'records': len(selected),
                           **{m: float(np.mean([r[m] for r in selected])) for m in metrics}})
    write_csv(output/'error_by_category.csv', categories)
    table = ['# Bảng sai số tổng hợp', '', 'Đơn vị: độ. Trung bình RMSE theo bản ghi; không gộp hai quy trình đánh giá thành một điểm.', '',
             '| Nhóm | Số bản | ERF total | VQF total | ERF heading | VQF heading | ERF tilt | VQF tilt |',
             '|---|---:|---:|---:|---:|---:|---:|---:|']
    for r in totals:
        table.append('| '+r['group']+' | '+str(r['records'])+' | '+' | '.join(
            f'{r[a+"_"+m]:.4f}' for m in METRICS for a in ('erf', 'vqf'))+' |')
    table += ['', 'BROAD: ENU tuyệt đối, score ở mẫu optical hợp lệ có chuyển động sau 30 s. OxIOD/Vicon: cùng mount fit trên 0–30 s; offset heading riêng từng filter từ 25–30 s, chấm sau 30 s.',
              'Tango chỉ chẩn đoán; chưa kiểm chứng đồng bộ và mounting. Nexus/Vicon cũng giữ nguyên row pairing của benchmark, chưa tự động sửa lag.',
              'Các file error_totals.csv và all_error_metrics.csv có thêm RMSE roll/pitch/yaw Euler ZYX (sai lệch bọc ±180°); chỉ số này nhạy với kỳ dị Euler và khác heading/tilt quaternion.', '']
    (output/'error_totals.md').write_text('\n'.join(table))
    with PdfPages(output/'error_totals.pdf') as pdf:
        wide_summary_page(pdf, 'Total error table: ERF / VQF', [
            f'{len(completed)} recordings; values are mean per-record RMSE in degrees.',
            'Total / heading / tilt use quaternion decomposition. Ground truth is the error reference.',
            'BROAD: absolute ENU, valid movement after 30 s. OxIOD/Vicon: prefix-aligned tracking after 30 s.',
            'Tango is diagnostic only. Protocols are not pooled into one headline score.'],
            ('Group', 'N', 'ERF total', 'VQF total', 'ERF heading', 'VQF heading', 'ERF tilt', 'VQF tilt'),
            [[r['group'].replace('oxiod_tango_diagnostic', 'Tango (diag.)'), r['records'],
              *[f'{r[a+"_"+m]:.3f}' for m in METRICS for a in ('erf', 'vqf')]] for r in totals])
        wide_summary_page(pdf, 'Euler angle error table: ERF / VQF', [
            'Mean per-record RMSE in degrees; differences wrapped to +/-180 degrees.',
            'Euler ZYX roll/pitch/yaw metrics are coordinate-dependent and can be large near pitch +/-90 degrees.',
            'These are supplementary metrics, distinct from quaternion heading/tilt errors.'],
            ('Group', 'N', 'ERF roll', 'VQF roll', 'ERF pitch', 'VQF pitch', 'ERF yaw', 'VQF yaw'),
            [[r['group'].replace('oxiod_tango_diagnostic', 'Tango (diag.)'), r['records'],
              *[f'{r[a+"_"+m+"_euler_rmse_deg"]:.3f}' for m in ('roll', 'pitch', 'yaw') for a in ('erf', 'vqf')]] for r in totals])
    # Keep an Excel workbook alongside portable CSVs for convenient sorting.
    try:
        from openpyxl import Workbook
        workbook = Workbook(); workbook.remove(workbook.active)
        for name, records in [('Totals', totals), ('Categories', categories), ('All recordings', completed)]:
            sheet = workbook.create_sheet(name); sheet.append(list(records[0]))
            for r in records: sheet.append(list(r.values()))
            sheet.freeze_panes = 'C2'; sheet.auto_filter.ref = sheet.dimensions
            for col in sheet.columns:
                col = list(col); sheet.column_dimensions[col[0].column_letter].width = min(65, max(15, len(str(col[0].value))+2))
        workbook.save(output/'error_tables.xlsx')
    except ImportError:
        pass
    all_paths = []; index_rows = []; html_lines = [
        '<!doctype html><html lang="vi"><meta charset="utf-8"><title>ERF / VQF / Ground truth</title>',
        '<style>body{font:16px system-ui;max-width:1250px;margin:35px auto;padding:0 20px}table{border-collapse:collapse;width:100%}td,th{padding:9px;border-bottom:1px solid #ddd;text-align:left}a{color:#075b9a}.note{background:#eef4f8;padding:15px}</style>',
        '<h1>ERF / VQF / Ground truth — toàn bộ dữ liệu</h1>',
        '<p class="note">Roll, pitch, heading của từng bản ghi và sai số quaternion so với ground truth. Mỗi PDF bản ghi có 2 trang. Vùng xám 0–30 s không được chấm điểm. Tango chỉ dùng chẩn đoán.</p>',
        '<p><a href="comparison.pdf">Biểu đồ sai số cột ngang</a> · <a href="error_totals.pdf">Bảng sai số tổng</a> · <a href="error_tables.xlsx">Excel</a> · <a href="all_orientation_comparisons.pdf">Tất cả đồ thị</a></p>']
    global_page = 1
    for name in ('broad', 'oxiod_vicon', 'oxiod_tango_diagnostic'):
        selected = [r for r in completed if r['group'] == name]
        if not selected: continue
        paths = [output/r['dataset']/'plots'/r['trial']/'comparison.pdf' for r in selected]
        merged = output/(name+'_orientation_comparisons.pdf'); merge_pdf(paths, merged); all_paths.extend(paths)
        html_lines += [f'<h2>{html.escape(name)} — {len(selected)} bản ghi</h2>',
                       f'<p><a href="{merged.name}">Mở toàn bộ đồ thị nhóm này</a></p>',
                       '<table><tr><th>Bản ghi</th><th>3 góc</th><th>Sai số</th><th>PDF</th><th>Heading RMSE ERF / VQF</th></tr>']
        for i, r in enumerate(selected):
            relative = f'{r["dataset"]}/plots/{r["trial"]}'
            index_rows.append({'group': name, 'trial': r['trial'], 'record_pdf': relative+'/comparison.pdf',
                               'group_pdf': merged.name, 'group_first_page': 2*i+1,
                               'all_pdf_first_page': global_page})
            global_page += 2
            html_lines.append(f'<tr><td>{html.escape(r["trial"])}</td><td><a href="{relative}/roll_pitch_heading.png">PNG</a></td>'
                f'<td><a href="{relative}/orientation_errors.png">PNG</a></td><td><a href="{relative}/comparison.pdf">2 trang</a></td>'
                f'<td>{r["erf_heading_rmse_deg"]:.3f}° / {r["vqf_heading_rmse_deg"]:.3f}°</td></tr>')
        html_lines.append('</table>')
    merge_pdf(all_paths, output/'all_orientation_comparisons.pdf')
    write_csv(output/'plot_index.csv', index_rows)
    html_lines.append('</html>'); (output/'index.html').write_text('\n'.join(html_lines))
    manifest = {'records': len(completed), 'groups': {r['group']: r['records'] for r in totals},
                'per_record_pdf_pages': 2, 'combined_pdf_pages': 2*len(completed), 'png_count': 2*len(completed),
                'full_rate_metrics': True, 'plot_max_points': args.max_points, 'ground_truth_used_by_filter': False,
                'scoring': 'Identical saved aligned reference and evaluation masks; no new alignment or lag correction',
                'source_sha256': hashlib.sha256(Path(__file__).read_bytes()).hexdigest()}
    (output/'plot_manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    shutil.copy2(Path(__file__), output/'source/app/run_experiment/plot_all_results.py')
    readme = output/'README.md'
    prefix = readme.read_text().split('\n## Complete trajectory plots and error tables', 1)[0]
    with readme.open('w') as stream:
        stream.write(prefix)
        stream.write('\n## Complete trajectory plots and error tables\n\nOpen `index.html` to browse all recordings. '
                     '`all_orientation_comparisons.pdf` contains two pages per recording (angles and quaternion errors). '
                     'Group PDFs: `broad_orientation_comparisons.pdf`, `oxiod_vicon_orientation_comparisons.pdf`, '
                     '`oxiod_tango_diagnostic_orientation_comparisons.pdf`.\n\n'
                     '`comparison.pdf` contains horizontal error bars for every recording and dataset/category summaries. '
                     '`error_totals.pdf/md/csv`, `all_error_metrics.csv`, `error_by_category.csv`, and `error_tables.xlsx` contain full error tables. '
                     'Euler roll/pitch/yaw metrics are supplementary and use wrapped angle differences.\n')
    print(json.dumps(manifest, indent=2), flush=True)


if __name__ == '__main__':
    main()
