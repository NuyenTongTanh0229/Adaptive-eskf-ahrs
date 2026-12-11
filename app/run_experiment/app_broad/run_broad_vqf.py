#!/usr/bin/env python3
"""Run local VQF online 9D on BROAD, optionally setting accel/mag time constants."""
import argparse
import ctypes
import csv
import json
from pathlib import Path
import subprocess
import tempfile
import numpy as np
from scipy.io import loadmat
from run_broad import evaluate
from plot_broad import plot_comparison


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--data', type=Path, default=Path('data/broad/data_mat'))
    p.add_argument('--baseline', type=Path, help='optional legacy ERF results with initial_yaw_aligned metrics')
    p.add_argument('--tau-acc', type=float, default=3.0)
    p.add_argument('--tau-mag', type=float, default=9.0)
    args = p.parse_args()
    if not all(np.isfinite(x) and x>0 for x in (args.tau_acc,args.tau_mag)):
        p.error('time constants must be finite and positive')
    repo = Path(__file__).resolve().parents[3]
    files = sorted(args.data.glob('*.mat'))
    if not files:
        p.error('no BROAD trials found')
    args.output.mkdir(parents=True, exist_ok=False)
    plots = args.output/'comparisons'
    plots.mkdir()
    revision = subprocess.check_output(['git', '-C', str(repo/'vqf'), 'rev-parse', 'HEAD'], text=True).strip()
    (args.output/'settings.json').write_text(json.dumps(dict(revision=revision,tauAcc=args.tau_acc,tauMag=args.tau_mag,other_parameters='VQF defaults'),indent=2)+'\n')
    baseline = ({r['trial']: r for r in json.loads((args.baseline/'summary.json').read_text())}
                if args.baseline else {})
    rows = []
    with tempfile.TemporaryDirectory(prefix='broad-vqf-') as tmp:
        libpath = Path(tmp)/'vqf.so'
        command = ['g++', '-O3', '-std=c++11', '-shared', '-fPIC',
                   '-I'+str(repo/'vqf/vqf/cpp'), str(repo/'app/run_experiment/app_broad/vqf_batch.cpp'),
                   str(repo/'vqf/vqf/cpp/vqf.cpp'), '-o', str(libpath)]
        subprocess.run(command, check=True)
        lib = ctypes.CDLL(str(libpath))
        array = np.ctypeslib.ndpointer(dtype=np.float64, flags='C_CONTIGUOUS')
        boolean = np.ctypeslib.ndpointer(dtype=np.bool_, flags='C_CONTIGUOUS')
        lib.broad_vqf_configured.argtypes = [ctypes.c_double, ctypes.c_ulong]+[array]*6+[boolean]*2+[ctypes.c_double]*2
        lib.broad_vqf_configured.restype = None
        for file in files:
            data = loadmat(file)
            gyr, acc, mag = [np.ascontiguousarray(data[k], dtype=np.float64) for k in ('imu_gyr','imu_acc','imu_mag')]
            n = len(acc)
            rate = float(data['sampling_rate'].item())
            if rate <= 0 or not np.isfinite(rate) or any(a.shape != (n,3) or not np.isfinite(a).all() for a in (gyr,acc,mag)):
                raise ValueError(f'invalid sensor data: {file}')
            q, bias, sigma = np.empty((n,4)), np.empty((n,3)), np.empty(n)
            rest, disturbed = np.empty(n, dtype=bool), np.empty(n, dtype=bool)
            lib.broad_vqf_configured(1/rate, n, gyr, acc, mag, q, bias, sigma, rest, disturbed,args.tau_acc,args.tau_mag)
            if not all(np.isfinite(a).all() for a in (q,bias,sigma)):
                raise ValueError(f'nonfinite VQF output: {file}')
            norm_error = float(np.max(np.abs(np.linalg.norm(q,axis=1)-1)))
            if norm_error > 1e-6:
                raise ValueError('quaternion normalization failed')
            target = args.output/(file.stem+'.csv')
            np.savetxt(target, np.column_stack((np.arange(n)/rate,q,bias,sigma,rest,disturbed)), delimiter=',',
                       header='time_s,qw,qx,qy,qz,bias_x,bias_y,bias_z,bias_sigma,rest_detected,mag_dist_detected', comments='')
            metrics, _, _ = evaluate(q,data['opt_quat'],data['movement'].ravel().astype(bool))
            row = dict(trial=file.stem,samples=n,rate_hz=rate,max_quaternion_norm_error=norm_error,
                       rest_fraction=float(rest.mean()),mag_dist_fraction=float(disturbed.mean()),**metrics)
            rows.append(row)
            plot_comparison(target,file,plots/(file.stem+'.png'),estimate_label='VQF online 9D')
            (args.output/'summary.json').write_text(json.dumps(rows,indent=2)+'\n')
            print(f'{file.stem}: {n} samples; aligned RMSE {metrics["initial_yaw_aligned"]["total_rmse_deg"]:.3f} deg',flush=True)
    with (args.output/'summary.csv').open('w',newline='') as f:
        writer=csv.writer(f)
        writer.writerow(['trial','samples','vqf_raw_total_deg','vqf_aligned_total_deg','erf_aligned_total_deg','vqf_aligned_heading_deg','erf_aligned_heading_deg','vqf_inclination_deg','erf_inclination_deg'])
        for r in rows:
            a=r['initial_yaw_aligned']; b=baseline.get(r['trial'],{}).get('initial_yaw_aligned',{})
            writer.writerow([r['trial'],r['samples'],r['raw']['total_rmse_deg'],a['total_rmse_deg'],b.get('total_rmse_deg',''),a['heading_rmse_deg'],b.get('heading_rmse_deg',''),a['inclination_rmse_deg'],b.get('inclination_rmse_deg','')])
    lines=['# VQF vs BROAD optical ground truth','',f'VQF source revision: `{revision}`.',
           f'Online causal 9D VQF; tauAcc={args.tau_acc:g}, tauMag={args.tau_mag:g}; all other C++ parameters default. Fresh state per trial; no offline smoothing.',
           'Input: original BROAD axes; gyro rad/s, accel m/s², mag unchanged. Sampling interval = 1/sampling_rate.',
           'Reference used only after estimation. Metrics use valid optical reference during movement.',
           'Aligned metrics apply one constant yaw offset from first valid reference, matching the ERF run.',
           'Black: ground truth. Orange: VQF. Rows: roll/pitch/yaw. Left: raw ENU; right: initial yaw aligned.',
           'Optional legacy ERF metrics are from the supplied baseline; use compare_broad_enu.py for ENU comparisons.',
           '',f'Trials: {len(rows)}; samples: {sum(r["samples"] for r in rows):,}.','',
           '| Metric (mean of trial RMSE, degrees) | VQF | ERF |','|---|---:|---:|']
    for k in ('total_rmse_deg','heading_rmse_deg','inclination_rmse_deg'):
        a=np.mean([r['initial_yaw_aligned'][k] for r in rows])
        b=(f"{np.mean([baseline[r['trial']]['initial_yaw_aligned'][k] for r in rows]):.3f}" if baseline else 'N/A')
        lines.append(f'| {k} | {a:.3f} | {b} |')
    lines+=['','## Comparison plots','']
    for r in rows:
        name=r['trial']; lines += [f'### {name}','',f'![{name}](comparisons/{name}.png)','']
    (args.output/'README.md').write_text('\n'.join(lines)+'\n')
    print('Completed:',args.output,flush=True)


if __name__ == '__main__':
    main()
