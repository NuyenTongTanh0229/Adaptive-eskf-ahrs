#!/usr/bin/env python3
"""Replay canonical sensor CSV and save result.csv plus a PDF report."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'common'))
from report import PdfPages, summary_page, orientation_page, diagnostics_page
import numpy as np


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True, help='new experiment directory')
    parser.add_argument('--exe', type=Path, default=REPO/'build/bin/fusion_replay')
    parser.add_argument('--config', type=Path, default=REPO/'config/config.conf')
    parser.add_argument('--calibration', type=Path, help='reuse/update an existing calibration state file')
    args = parser.parse_args()
    for path in (args.input, args.exe, args.config):
        if not path.is_file():
            parser.error(f'file not found: {path}')
    args.output.mkdir(parents=True, exist_ok=False)
    config = args.output/'fusion.conf'
    shutil.copy2(args.config, config)
    result = subprocess.run([str(args.exe.resolve()), '--input', str(args.input.resolve()),
                             '--output', str(args.output/'result.csv'), '--config', str(config),
                             '--calibration', str(args.calibration or args.output/'calibration.def')],
                            capture_output=True, text=True)
    (args.output/'replay.log').write_text(result.stdout+result.stderr)
    if result.returncode:
        parser.exit(1, result.stderr)
    out = np.atleast_1d(np.genfromtxt(args.output/'result.csv', delimiter=',', names=True))
    q = np.column_stack([out[key] for key in ('qw', 'qx', 'qy', 'qz')])
    if not len(out) or not np.isfinite(q).all() or np.max(abs(np.linalg.norm(q, axis=1)-1)) > 1e-5:
        raise ValueError('invalid replay quaternion output')
    frame = 'ENU'
    for line in config.read_text().splitlines():
        setting = line.split('#', 1)[0].strip()
        if '=' in setting:
            key, value = (part.strip() for part in setting.split('=', 1))
            if key == 'ekf.frame':
                frame = value
    summary = dict(input=str(args.input.resolve()), input_sha256=hashlib.sha256(args.input.read_bytes()).hexdigest(),
                   samples=len(out), frame=frame, rest_fraction=float(out['rest_detected'].mean()),
                   bias_initialized=bool(out['bias_initialized'][-1]), reference_available=False)
    with PdfPages(args.output/'report.pdf') as pdf:
        summary_page(pdf, 'CSV sensor experiment', [
            f'Input: {args.input.resolve()}', f'Samples: {len(out):,} | Output frame: {frame}',
            f'Rest fraction: {summary["rest_fraction"]:.3f} | Bias initialized: {summary["bias_initialized"]}',
            f'Calibration state: {args.calibration or args.output/"calibration.def"}',
            'No reference orientation provided: this report does not claim an accuracy RMSE.',
            'Accel and gyro inputs must already be in g and rad/s, using common body axes.'])
        orientation_page(pdf, args.input.stem, out['time_s'], {'ERF': q}, frame=frame)
        diagnostics_page(pdf, args.input.stem, out)
    (args.output/'summary.json').write_text(json.dumps(summary, indent=2)+'\n')
    print(f'Processed {len(out):,} samples -> {args.output}/report.pdf')


if __name__ == '__main__':
    main()
