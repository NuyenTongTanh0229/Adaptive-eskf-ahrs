#!/usr/bin/env python3
"""Tune VQF time constants on the same declared ERF training split."""
import argparse
import ctypes
import itertools
import json
from pathlib import Path
import subprocess
import tempfile
import numpy as np
from scipy.io import loadmat
from compare_broad_enu import metrics
from tune_broad import TRAIN


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    args=p.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    repo=Path(__file__).resolve().parents[3]
    trials=[]
    for f in sorted((repo/'data/broad/data_mat').glob('*.mat')):
        if int(f.name[:2]) not in TRAIN: continue
        d=loadmat(f); hz=float(d['sampling_rate'].item()); n=len(d['imu_acc'])
        sensors=[np.ascontiguousarray(d[k],dtype=np.float64) for k in ('imu_gyr','imu_acc','imu_mag')]
        ref=d['opt_quat']; mask=np.isfinite(ref).all(axis=1)&(np.linalg.norm(ref,axis=1)>1e-8)&d['movement'].ravel().astype(bool)&(np.arange(n)/hz>=30)
        trials.append((f.stem,hz,sensors,ref,mask))
    rows=[]
    with tempfile.TemporaryDirectory(prefix='vqf-tune-') as tmp:
        libpath=Path(tmp)/'vqf.so'
        subprocess.run(['g++','-O3','-std=c++11','-shared','-fPIC','-I'+str(repo/'vqf/vqf/cpp'),str(repo/'app/run_experiment/app_broad/vqf_batch.cpp'),str(repo/'vqf/vqf/cpp/vqf.cpp'),'-o',str(libpath)],check=True)
        lib=ctypes.CDLL(str(libpath))
        arr=np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')
        boolean=np.ctypeslib.ndpointer(dtype=np.bool_,flags='C_CONTIGUOUS')
        lib.broad_vqf_configured.argtypes=[ctypes.c_double,ctypes.c_ulong]+[arr]*6+[boolean]*2+[ctypes.c_double]*2
        lib.broad_vqf_configured.restype=None
        candidates=[(3.,9.)]+list(itertools.product((1.,3.,6.),(3.,9.,18.,30.)))
        for tau_a,tau_m in candidates:
            results=[]
            for name,hz,sensors,ref,mask in trials:
                n=len(ref); q=np.empty((n,4)); bias=np.empty((n,3)); sigma=np.empty(n)
                rest=np.empty(n,dtype=bool); disturbed=np.empty(n,dtype=bool)
                lib.broad_vqf_configured(1/hz,n,*sensors,q,bias,sigma,rest,disturbed,tau_a,tau_m)
                if not np.isfinite(q).all() or np.max(np.abs(np.linalg.norm(q,axis=1)-1))>1e-6:
                    raise ValueError('invalid VQF output')
                results.append(dict(trial=name,**metrics(q,ref,mask)))
            score=float(np.mean([r['total_rmse_deg'] for r in results]))
            rows.append(dict(tauAcc=tau_a,tauMag=tau_m,score=score,trials=results))
            print('VQF',tau_a,tau_m,'training total RMSE',round(score,4),flush=True)
    best=min(rows,key=lambda r:r['score'])
    (args.output/'candidates.json').write_text(json.dumps(rows,indent=2)+'\n')
    (args.output/'selection.json').write_text(json.dumps(dict(selected=best,training_trials=[r[0] for r in trials],other_parameters='VQF defaults',objective='same ENU total RMSE, movement after 30s, as ERF tuning'),indent=2)+'\n')
    print('SELECTED',best['tauAcc'],best['tauMag'],best['score'],flush=True)


if __name__=='__main__': main()
