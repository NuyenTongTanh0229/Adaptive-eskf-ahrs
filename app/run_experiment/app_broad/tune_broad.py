#!/usr/bin/env python3
"""Small, declared training-only parameter search. Does not initialize from reference."""
import argparse
import itertools
import json
import os
from pathlib import Path
import subprocess
import tempfile
import numpy as np
from scipy.io import loadmat
from compare_broad_enu import metrics, read_result, config_frame, to_enu

TRAIN = (1, 4, 6, 10, 19, 21, 24, 28, 37)


def config_text(base, changes):
    lines = []
    for line in base.splitlines():
        key = line.split('=', 1)[0].strip()
        if '=' in line and key in changes:
            line = f'{key} = {changes[key]:.12g}'
        lines.append(line)
    return '\n'.join(lines)+'\n'


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--exe', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True)
    p.add_argument('--base', type=Path, default=Path('config/config.conf'))
    p.add_argument('--model-floor-search', action='store_true', help='also preserve model uncertainty after adaptive noise learning')
    p.add_argument('--baseline-only', action='store_true', help='evaluate this exact config on training trials')
    p.add_argument('--robust-search', action='store_true', help='include effective gyro model noise in raw gravity updates')
    p.add_argument('--diagnostic-trials', nargs='+', type=int, help='explicit exploratory subset, not held-out evaluation')
    args = p.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    files = sorted(Path('data/broad/data_mat').glob('*.mat'))
    selected_trials = args.diagnostic_trials or TRAIN
    train = [f for f in files if int(f.name[:2]) in selected_trials]
    base = args.base.read_text()
    frame = config_frame(base)
    loaded = [(f, loadmat(f)) for f in train]
    gyro_var, accel_var, mag_var, mag_delta, acc_delta = [], [], [], [], []
    for f, d in loaded:
        n = int(5*float(d['sampling_rate'].item()))
        g, a, m = [np.array(d[k][:n], dtype=float, copy=True) for k in ('imu_gyr','imu_acc','imu_mag')]
        a /= 9.81
        m /= np.linalg.norm(m,axis=1)[:,None]
        # Qualify calibration using sensors only; no optical/movement labels.
        if np.max(np.std(g,axis=0)) > np.deg2rad(.3) or np.linalg.norm(np.mean(g,axis=0)) > np.deg2rad(1) or np.std(np.linalg.norm(a,axis=1)) > .02:
            raise ValueError(f'initial calibration window not stationary: {f}')
        gyro_var.append(np.mean(np.var(g,axis=0,ddof=1)))
        accel_var.append(np.mean(np.var(a,axis=0,ddof=1)))
        mag_var.append(np.mean(np.var(m,axis=0,ddof=1)))
        mag_delta.extend(np.sum((m-m[0])**2,axis=1).tolist())
        au=a/np.linalg.norm(a,axis=1)[:,None]
        acc_delta.extend(np.sum((au-au[0])**2,axis=1).tolist())
        # Calibration must never change samples subsequently fed into replay.
        original = loadmat(f)
        for key in ('imu_gyr','imu_acc','imu_mag'):
            if not np.array_equal(d[key],original[key]):
                raise ValueError(f'calibration mutated input: {f}, {key}')
    measured=dict(gyro_variance=float(np.median(gyro_var)),accel_variance=float(np.median(accel_var)),
                  mag_unit_variance=float(np.median(mag_var)),
                  mag_anchor_delta_sq=float(np.quantile(mag_delta,.999)*2),
                  acc_anchor_delta_sq=float(np.quantile(acc_delta,.999)*2))
    common={
        'ekf.gyro_floor':measured['gyro_variance']*.25,
        'ekf.accel_floor':measured['accel_variance'],
        'ekf.mag_floor':measured['mag_unit_variance'],
    }
    candidates=[('baseline',{})]
    # R includes model/motion uncertainty; avoid equating it to stationary sensor noise.
    if args.baseline_only:
        pass
    elif args.robust_search:
        for ar,mr,gr in itertools.product((.004,.04),(.01,.1),(.0001,.001,.01)):
            candidates.append((f'acc{ar:g}_mag{mr:g}_gyro{gr:g}',
                               {**common,'ekf.accel_floor':ar,'ekf.mag_floor':mr,
                                'ekf.gyro_floor':gr}))
    elif args.model_floor_search:
        for ar, mr, drift in itertools.product((.004,.04),(.01,.1,1.),(.1,.01)):
            candidates.append((f'acc{ar:g}_mag{mr:g}_drift{drift:g}',
                               {**common,'ekf.accel_floor':ar,'ekf.mag_floor':mr,
                                'adaptive.bias_process_sigma':np.deg2rad(drift)}))
    else:
        for ar, mr in itertools.product((.0004,.004,.04),(.001,.01,.05)):
            candidates.append((f'acc{ar:g}_mag{mr:g}',{**common,'ekf.accel_floor':ar,'ekf.mag_floor':mr}))
    allrows=[]
    with tempfile.TemporaryDirectory(prefix='erf-tune-') as tmp:
        tmp=Path(tmp)
        sources=[]
        for f,d in loaded:
            n=len(d['imu_acc']); rate=float(d['sampling_rate'].item()); time=np.arange(n)/rate
            source=tmp/(f.stem+'-input.csv')
            values=np.column_stack((time,np.full(n,1/rate),d['imu_acc']/9.81,d['imu_gyr'],d['imu_mag'],np.ones(n)))
            np.savetxt(source,values,delimiter=',',header='time_s,dt_s,ax_g,ay_g,az_g,gx_rad_s,gy_rad_s,gz_rad_s,mx,my,mz,mag_fresh',comments='',fmt=['%.17g']*11+['%d'])
            ref=d['opt_quat']; mask=np.isfinite(ref).all(axis=1)&(np.linalg.norm(ref,axis=1)>1e-8)&d['movement'].ravel().astype(bool)&(time>=30)
            sources.append((f,source,d,time,mask))
        for name,changes in candidates:
            conf=args.output/(name+'.conf'); conf.write_text(config_text(base,changes))
            trials=[]
            for f,source,d,time,mask in sources:
                target=tmp/'out.csv'
                if target.exists(): target.unlink()
                state=tmp/(name+'-'+f.stem+'.calibration.def')
                subprocess.run([str(args.exe.resolve()),'--config',str(conf),'--calibration',str(state),
                                '--input',str(source),'--output',str(target)],check=True,capture_output=True,text=True)
                out,q=read_result(target,len(time),time)
                q=to_enu(q,frame)
                row=dict(trial=f.stem,**metrics(q,d['opt_quat'],mask),rest_fraction=float(out['rest_detected'].mean()),bias_initialized=bool(out['bias_initialized'][-1]))
                trials.append(row)
            score=float(np.mean([r['total_rmse_deg'] for r in trials]))
            allrows.append(dict(name=name,score=score,changes=changes,trials=trials))
            print(name,'training mean total RMSE',round(score,4),'rest',round(np.mean([r['rest_fraction'] for r in trials]),3),'bias startup',sum(r['bias_initialized'] for r in trials),flush=True)
            (args.output/'candidates.json').write_text(json.dumps(allrows,indent=2)+'\n')
    best=min(allrows,key=lambda r:r['score'])
    manifest=dict(training_trials=[f.stem for f in train],validation_trials=[f.stem for f in files if int(f.name[:2]) not in selected_trials],
                  calibration='first 5 seconds of training trials, stationary qualification from sensors only',
                  measured=measured,selected=best['name'],selected_changes=best['changes'],
                  objective='mean training trial total RMSE, valid movement after 30 seconds, ENU, no yaw fit',
                  rate_note='actual dt is 1/sampling_rate (BROAD 0.0035 s)',
                  limitation='split declared after prior exploration of the dataset; validation is not an unseen external dataset')
    (args.output/'selection.json').write_text(json.dumps(manifest,indent=2)+'\n')
    (args.output/'selected.conf').write_text(config_text(base,best['changes']))
    print('SELECTED',best['name'],best['score'],flush=True)


if __name__=='__main__':
    main()
