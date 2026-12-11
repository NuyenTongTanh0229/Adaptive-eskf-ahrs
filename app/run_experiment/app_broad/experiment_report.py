"""BROAD Euler metrics and reproducible CSV/PNG/SVG/PDF exports."""
import csv
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from report import euler, PdfPages, summary_page

ANGLE_KEYS = ('roll_rmse_deg', 'pitch_rmse_deg', 'yaw_rmse_deg')
METRIC_KEYS = ANGLE_KEYS + ('total_rmse_deg', 'heading_rmse_deg', 'inclination_rmse_deg')
COLORS = {'ERF': '#e87518', 'VQF': '#1976d2', 'Ground truth': '#17212b'}


def angle_metrics(q, ref, mask):
    """Euler ZYX RMSE; wrap each component difference to [-180, 180)."""
    if not mask.any():
        raise ValueError('no valid evaluation samples')
    q = q[mask]/np.linalg.norm(q[mask], axis=1)[:, None]
    ref = ref[mask]/np.linalg.norm(ref[mask], axis=1)[:, None]
    delta = (euler(q)-euler(ref)+180) % 360-180
    return dict(zip(ANGLE_KEYS, np.sqrt(np.mean(delta*delta, axis=0)).tolist()))


def write_table(output, rows):
    columns = ['trial', 'samples', 'post_warmup_samples'] + [
        f'{algorithm}_{phase}_{key}' for algorithm in ('erf', 'vqf')
        for phase in ('all_movement', 'post_warmup') for key in METRIC_KEYS]
    records = []
    for row in rows:
        record = dict(trial=row['trial'], samples=row['samples'],
                      post_warmup_samples=row['evaluation_samples']['post_warmup'])
        for algorithm in ('erf', 'vqf'):
            for phase in ('all_movement', 'post_warmup'):
                for key in METRIC_KEYS:
                    record[f'{algorithm}_{phase}_{key}'] = row[algorithm][phase][key]
        records.append(record)
    mean = dict(trial='MEAN', samples='', post_warmup_samples='')
    mean.update({key: float(np.mean([r[key] for r in records])) for key in columns[3:]})
    with (output/'summary.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        writer.writerows(records+[mean])
    # Compact table for the primary roll/pitch/yaw comparison.
    columns = ['trial']+[f'{algorithm}_{key}' for algorithm in ('erf', 'vqf') for key in ANGLE_KEYS]
    with (output/'angle_errors.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        for row in rows:
            writer.writerow({'trial': row['trial'], **{
                f'{algorithm}_{key}': row[algorithm]['post_warmup'][key]
                for algorithm in ('erf', 'vqf') for key in ANGLE_KEYS}})
        writer.writerow({'trial': 'MEAN', **{
            f'{algorithm}_{key}': float(np.mean([r[algorithm]['post_warmup'][key] for r in rows]))
            for algorithm in ('erf', 'vqf') for key in ANGLE_KEYS}})


def save_figure(fig, path, pdf):
    fig.savefig(path.with_suffix('.png'), dpi=150, bbox_inches='tight')
    fig.savefig(path.with_suffix('.svg'), bbox_inches='tight')
    pdf.savefig(fig, bbox_inches='tight')
    plt.close(fig)


def horizontal_chart(path, labels, erf, vqf, title, pdf):
    fig, ax = plt.subplots(figsize=(12, max(3.5, len(labels)*.38+1.7)))
    positions = np.arange(len(labels))
    ax.barh(positions-.19, erf, height=.36, color=COLORS['ERF'], label='ERF')
    ax.barh(positions+.19, vqf, height=.36, color=COLORS['VQF'], label='VQF')
    ax.set_yticks(positions, labels)
    ax.invert_yaxis()
    ax.set_xlabel('RMSE (degrees; lower is better)')
    ax.set_title(title)
    ax.grid(axis='x', alpha=.22)
    ax.set_axisbelow(True)
    ax.legend()
    fig.tight_layout()
    save_figure(fig, path, pdf)


def orientation_chart(path, name, time, estimates, warmup, pdf):
    fig, axes = plt.subplots(3, 1, figsize=(15, 9), sharex=True)
    indices = np.unique(np.r_[np.arange(0, len(time), max(1, len(time)//6000)), len(time)-1])
    for label, q in estimates.items():
        angles = euler(q)[indices]
        for axis, ax in enumerate(axes):
            values = angles[:, axis].copy()
            jumps = np.flatnonzero(np.abs(np.diff(values))>180)+1
            values[jumps] = np.nan
            ax.plot(time[indices], values, color=COLORS[label], label=label, linewidth=.8, alpha=.85)
    for ax, angle in zip(axes, ('Roll', 'Pitch', 'Yaw')):
        ax.axvspan(0, min(warmup, time[-1]), color='gray', alpha=.12)
        ax.set_ylabel(angle+' (deg)')
        ax.grid(alpha=.2)
    axes[0].legend(loc='upper right')
    axes[-1].set_xlabel('Time (s)')
    fig.suptitle(name+' — ERF / VQF / optical ground truth\nENU, Euler ZYX; no reference alignment; gray = scoring warmup')
    fig.tight_layout(rect=(0, 0, 1, .94))
    save_figure(fig, path, pdf)
