"""PDF pages shared by dataset experiment applications; no filter logic."""
import os
import textwrap

os.environ.setdefault('MPLCONFIGDIR', '/tmp/erf-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
import numpy as np


def summary_page(pdf, title, lines, columns=(), rows=()):
    fig = plt.figure(figsize=(8.27, 11.69))
    fig.text(.07, .94, title, fontsize=19, weight='bold', color='#18354a')
    y = .89
    for line in lines:
        for wrapped in textwrap.wrap(str(line), width=88) or ['']:
            fig.text(.07, y, wrapped, fontsize=10, va='top')
            y -= .023
        y -= .009
    if rows:
        ax = fig.add_axes([.07, .27, .86, .25])
        ax.axis('off')
        table = ax.table(cellText=rows, colLabels=columns, cellLoc='center', loc='center')
        table.auto_set_font_size(False)
        table.set_fontsize(10)
        table.scale(1, 1.8)
        for (r, _), cell in table.get_celld().items():
            if r == 0:
                cell.set_facecolor('#18354a')
                cell.set_text_props(color='white', weight='bold')
            elif r % 2:
                cell.set_facecolor('#edf3f7')
    fig.text(.07, .08, 'ERF experiment report | Full-resolution data used for metrics.',
             fontsize=9, color='#526675')
    pdf.savefig(fig)
    plt.close(fig)


def euler(q):
    w, x, y, z = q.T
    return np.rad2deg(np.column_stack((
        np.arctan2(2*(w*x+y*z), 1-2*(x*x+y*y)),
        np.arcsin(np.clip(2*(w*y-z*x), -1, 1)),
        np.arctan2(2*(w*z+x*y), 1-2*(y*y+z*z)))))


def orientation_page(pdf, title, time, estimates, warmup=0, frame='ENU', note=''):
    fig, axes = plt.subplots(3, 1, figsize=(11.69, 8.27), sharex=True)
    stride = max(1, len(time)//6000)
    indices = np.unique(np.r_[np.arange(0, len(time), stride), len(time)-1])
    for (label, q), color in zip(estimates.items(), ('#e87518', '#16232b', '#1976d2')):
        angles = euler(q)[indices]
        for i, ax in enumerate(axes):
            values = angles[:, i].copy()
            values[np.flatnonzero(np.abs(np.diff(values)) > 180)+1] = np.nan
            ax.plot(time[indices], values, label=label, color=color, linewidth=.8, alpha=.9)
    for ax, label in zip(axes, ('Roll', 'Pitch', 'Yaw')):
        if warmup > 0:
            ax.axvspan(time[0], min(warmup, time[-1]), color='gray', alpha=.12)
        ax.set_ylabel(label+' (deg)')
        ax.grid(alpha=.25)
    axes[0].legend(loc='upper right', fontsize=9)
    axes[-1].set_xlabel('Time (s)')
    fig.suptitle(title+'\n'+frame+' | Euler ZYX | '+note, fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, .94))
    pdf.savefig(fig)
    plt.close(fig)


def diagnostics_page(pdf, title, out):
    fig, axes = plt.subplots(2, 1, figsize=(11.69, 8.27), sharex=True)
    time = out['time_s']
    for axis, name in enumerate('xyz'):
        axes[0].plot(time, np.rad2deg(out[f'b{name}_rad_s']), label=name.upper(), linewidth=.8)
    for i, name in enumerate(('rest_detected', 'heading_used', 'bias_initialized')):
        axes[1].step(time, out[name]+1.5*i, label=name, linewidth=.7, where='post')
    for ax in axes:
        ax.grid(alpha=.25)
        ax.legend(loc='upper right', fontsize=8)
    axes[0].set_ylabel('Gyro bias (deg/s)')
    axes[1].set_ylabel('State flags (offset)')
    axes[1].set_xlabel('Time (s)')
    fig.suptitle(title+' - bias and state', fontsize=12)
    fig.tight_layout(rect=(0, 0, 1, .95))
    pdf.savefig(fig)
    plt.close(fig)
