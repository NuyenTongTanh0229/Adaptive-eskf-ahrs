#!/usr/bin/env python3
"""Paired bias/noise component ablations on frozen VQF-paper references and masks."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import ctypes as C
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import numpy as np
from run import ROOT, HERE, ptr, register, build
from tune_config import load_cache
from common.comparison_metrics import align_heading
from common.results import save_recording, finish_report, write_table

VARIANTS = {
    'Original': {'FUSION_MOTION_BIAS': 0},
    'Unblocked': {},
    'NoNoiseLearning': {'FUSION_LEARN_NOISE': 0},
    'NoAdaptive': {'FUSION_ADAPTIVE_NOISE': 0},
    'NoBias': {'FUSION_ESTIMATE_BIAS': 0},
    'Neither': {'FUSION_ADAPTIVE_NOISE': 0, 'FUSION_ESTIMATE_BIAS': 0},
}
SOURCES = ['src/core/Eskf.c', 'src/core/adaptive_noise.c',
           'src/config/fusion_options.c', 'src/math/utils_math.c',
           'src/pipeline/fusion_pipeline.c', 'src/pipeline/fusion_calibration.c',
           'app/run_experiment/common/options_file.c', 'app/run_experiment/common/proposed_trace.c']
INCLUDES = ['src', 'src/core', 'src/math', 'src/config', 'src/pipeline', 'app/run_experiment/common']


def compile_variant(root, output, flags):
    subprocess.run(['cc', '-O3', '-shared', '-fPIC', '-std=c11',
                    *['-D'+k+'='+str(v) for k,v in flags.items()],
                    *['-I'+str(root/p) for p in INCLUDES],
                    *[str(root/p) for p in SOURCES], '-lm', '-o', str(output)], check=True)
    lib=C.CDLL(str(output));f=lib.trace_proposed
    f.argtypes=[C.c_char_p,C.c_ulong]+[C.c_void_p]*7
    return lib


def aligned(q,e):
    if e['dataset']=='oxiod':return align_heading(q,e['ref'],e['time'],e['fit'],e['prefix'])[0]
    if e['dataset']!='broad':return register(q,e['ref'],e['fit'])[0]
    return q


def run_variant(lib, config, e):
    n=len(e['time']);q=np.empty((n,4));trace=np.empty((n,16))
    code=lib.trace_proposed(str(config).encode(),n,*map(ptr,[*e['arrays'],q,trace]))
    if code:raise RuntimeError(f"{e['name']}: filter failed at {code}")
    if not np.isfinite(q).all() or not np.isfinite(trace).all():raise ValueError('Nonfinite replay')
    return aligned(q,e),trace


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,default=ROOT/'Results/ablation_bias_noise')
    p.add_argument('--cache',type=Path,default=ROOT/'Results/archive/vqf_paper_subset_scale3')
    p.add_argument('--baseline-source',type=Path,help='Optional frozen pre-change source; otherwise use FUSION_MOTION_BIAS=0')
    p.add_argument('--jobs',type=int,default=4)
    a=p.parse_args();out=a.output.resolve();out.mkdir(parents=True,exist_ok=True)
    if (out/'summary.csv').exists():p.error('Output already contains a completed report; choose another folder')
    (out/'bin').mkdir(exist_ok=True)
    if not (out/'config.conf').exists():shutil.copy2(ROOT/'config/config.conf',out/'config.conf')
    config=out/'config.conf'
    current=out/'source/current'
    for rel in ['src','app/run_experiment']:
        if (current/rel).exists():shutil.rmtree(current/rel)
        shutil.copytree(ROOT/rel,current/rel,ignore=shutil.ignore_patterns('__pycache__','*.pyc'))
    source_hashes={str(f.relative_to(current)):hashlib.sha256(f.read_bytes()).hexdigest()
                   for f in current.rglob('*') if f.is_file() and '__pycache__' not in str(f)}
    baseline=a.baseline_source.resolve() if a.baseline_source else current
    libs={k:compile_variant(baseline if k=='Original' else current,out/'bin'/(k+'.so'),
                            {} if k=='Original' and a.baseline_source else flags) for k,flags in VARIANTS.items()}
    # VQF is replayed with exactly the standard runner's fixed-rate parameters.
    _,vqf=build();g=vqf.run_vqf_mode
    g.argtypes=[C.c_int,C.c_double,C.c_double,C.c_ulong]+[C.c_void_p]*9
    entries=load_cache(a.cache.resolve())
    cache_hashes={str(f.relative_to(a.cache.resolve())):hashlib.sha256(f.read_bytes()).hexdigest()
                  for f in sorted(a.cache.resolve().glob('*/*/*')) if f.name in ['predictions.npz','metadata.json']}
    counts={d:sum(e['dataset']==d for e in entries) for d in ['broad','oxiod','repoimu','sassari']}
    if counts!={'broad':39,'oxiod':71,'repoimu':21,'sassari':18}:raise ValueError(counts)
    manifest=dict(proposed='paired component ablations',selection='vqf-paper',variants=VARIANTS,
                  counts=counts,config_sha256=hashlib.sha256(config.read_bytes()).hexdigest(),source_sha256=source_hashes,
                  baseline_source=str(baseline),reference_cache=str(a.cache.resolve()),
                  reference_cache_sha256=cache_hashes,
                  protocol='Same sensors, frozen optical registration, calibration prefix, scoring masks and config for every variant. Each filter starts fresh. No tuning on evaluation samples.',
                  adaptive_off='Freeze sensor variances at max(initial,floor); disable residual/motion covariance inflation and magnetic-weight covariance scaling. The filtered-gravity branch also omits its covariance normalization factor; raw-accel normalization remains. Keep magnetic validity/rejection, reference tracking, tilt uncertainty, dt scaling and rest detection.',
                  no_learning='Only freeze learned sensor variances; retain all dynamic covariance inflation.',
                  bias_off='Zero nominal bias and bias covariance; disable startup, rest and gravity/heading bias corrections. Keep noise learning and rest detection.',
                  unblocked='Preserve geometric gravity attitude gain and world-Z heading attitude projection; use covariance-derived bias gain for both. Existing input/magnetic qualification and physical +/-2 deg/s bias bound remain.',
                  limitation='Ablation study on these recordings, not independent evidence of generalization; filtered gravity shares gyro history and is temporally correlated.')
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2))
    rows=[];diagnostics=[]
    def evaluate(e):
        predictions={};stats=[]
        for name,lib in libs.items():
            q,t=run_variant(lib,config,e);predictions[name]=q
            moving=~t[:,3].astype(bool);db=np.linalg.norm(np.diff(t[:,:3],axis=0),axis=1)
            stats.append(dict(dataset=e['dataset'],recording=e['name'],model=name,
                              moving_samples=int(moving.sum()),moving_bias_updates=int(np.sum(moving[1:]&(db>1e-10))),
                              bias_limit_fraction=float(np.mean(np.any(np.abs(t[:,:3])>=np.deg2rad(2)*.999,axis=1))),
                              max_bias_deg_s=float(np.rad2deg(np.abs(t[:,:3]).max())),
                              final_bias_x_deg_s=float(np.rad2deg(t[-1,0])),final_bias_y_deg_s=float(np.rad2deg(t[-1,1])),final_bias_z_deg_s=float(np.rad2deg(t[-1,2])),
                              rest_fraction=float(t[:,3].mean()),heading_fraction=float(t[:,5].mean())))
            if name in ['NoBias','Neither'] and np.any(t[:,:3]!=0):raise AssertionError('Bias-off must stay zero')
            if name in ['NoNoiseLearning','NoAdaptive','Neither'] and (np.any(t[:,8:11]!=t[0,8:11]) or np.any(t[:,11:14]!=t[0,11:14])):
                raise AssertionError('Disabled variance learning changed sensor variances')
        dt,acc,gyro,mag,fresh=e['arrays'];n=len(dt)
        if not np.allclose(dt,np.median(dt),rtol=.02,atol=1e-6):raise ValueError('VQF requires fixed-rate samples')
        mt=e['time'][fresh.astype(bool)];mag_dt=float(np.median(np.diff(mt))) if len(mt)>1 else float(np.median(dt))
        q=np.empty((n,4));b=np.empty((n,3));sigma=np.empty(n);rest=np.empty(n,dtype=np.bool_);disturbed=np.empty(n,dtype=np.bool_)
        g(9,float(np.median(dt)),mag_dt,n,*map(ptr,[gyro,np.ascontiguousarray(acc*9.81),mag,fresh,q,b,sigma,rest,disturbed]))
        predictions['VQF']=aligned(q,e)
        return e,predictions,stats
    with ThreadPoolExecutor(max_workers=a.jobs) as pool:
        # Bound pending full-resolution predictions to limit memory use.
        pending={i:pool.submit(evaluate,e) for i,e in enumerate(entries[:a.jobs])}
        for i in range(len(entries)):
            e,predictions,stats=pending.pop(i).result()
            j=i+a.jobs
            if j<len(entries):pending[j]=pool.submit(evaluate,entries[j])
            rows.extend(save_recording(out,e['dataset'],e['name'],e['time'],e['ref'],predictions,e['mask'],e['prefix'],
                                       dict(reference_cache=str(a.cache/e['dataset']/e['name']),calibration_seconds=e['prefix'],frozen_reference=True)))
            diagnostics.extend(stats)
            write_table(out/'metrics_per_recording.csv',rows);write_table(out/'bias_diagnostics.csv',diagnostics)
            print(f"[{i+1}/{len(entries)}] {e['dataset']}/{e['name']}",flush=True)
    aggregate=finish_report(out,rows,manifest,[],[])
    deltas=[]
    for r in aggregate:
        ref=next(x for x in aggregate if x['dataset']==r['dataset'] and x['model']=='Unblocked')
        group=[x for x in rows if x['dataset']==r['dataset'] and x['model']==r['model']]
        controls={x['recording']:x for x in rows if x['dataset']==r['dataset'] and x['model']=='Unblocked'}
        delta=r['total_rmse_deg']-ref['total_rmse_deg']
        deltas.append(dict(dataset=r['dataset'],model=r['model'],total_rmse_deg=r['total_rmse_deg'],
                           delta_vs_unblocked_deg=delta,delta_vs_unblocked_percent=100*delta/ref['total_rmse_deg'],
                           recordings_better_than_unblocked=sum(x['total_rmse_deg']<controls[x['recording']]['total_rmse_deg']-1e-9 for x in group),
                           recordings_worse_than_unblocked=sum(x['total_rmse_deg']>controls[x['recording']]['total_rmse_deg']+1e-9 for x in group)))
    write_table(out/'component_effects.csv',deltas)
    lines=['# Bias and adaptive-noise ablation','',manifest['protocol'],'',
           '| Dataset | Original | Unblocked | No noise learning | No adaptive | No bias | Neither | VQF |',
           '|---|---:|---:|---:|---:|---:|---:|---:|']
    for d in counts:
        scores={r['model']:r['total_rmse_deg'] for r in aggregate if r['dataset']==d}
        lines.append('| '+d+' | '+' | '.join(f'{scores[k]:.4f}' for k in [*VARIANTS,'VQF'])+' |')
    lines+=['','All values are sample-weighted SO(3) RMSE in degrees; lower is better. RPY metrics are in summary.csv and each dataset/errors.log.',
            '',*['- '+k+': '+manifest[k] for k in ['unblocked','no_learning','adaptive_off','bias_off']],
            '- Original: frozen pre-change source when supplied; otherwise the blocked-motion-bias control.',
            '', 'error/: horizontal RMSE charts. compare/: GT and all variants, images only. result/: full-resolution GT and all seven predictions in one CSV per recording.',
            'component_effects.csv: paired deltas and per-recording wins/losses. bias_diagnostics.csv: moving bias updates and saturation. source/, config.conf and manifest.json preserve reproduction inputs.',
            '',manifest['limitation'],'']
    (out/'README.md').write_text('\n'.join(lines))
    print('COMPLETE '+str(out),flush=True)

if __name__=='__main__':main()
