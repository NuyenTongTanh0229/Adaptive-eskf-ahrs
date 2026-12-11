#!/usr/bin/env python3
"""One-component-at-a-time filter audit with frozen data, scoring and source copies."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import ctypes as C
import hashlib
import json
from pathlib import Path
import shutil
import time
import numpy as np
from run import ROOT, ptr
from ablation import compile_variant, run_variant
from tune_config import load_cache
from common.comparison_metrics import errors
from common.results import euler, euler_error, write_table

KEYS=('total_rmse_deg','heading_rmse_deg','tilt_rmse_deg','roll_rmse_deg','pitch_rmse_deg','yaw_rmse_deg')
DATASETS=('broad','oxiod','repoimu','sassari')


def snapshot(root,destination):
    for rel in ['src','app/run_experiment']:
        dest=destination/rel
        if dest.exists():shutil.rmtree(dest)
        shutil.copytree(root/rel,dest,ignore=shutil.ignore_patterns('__pycache__','*.pyc'))


def hash_sources(root):
    return {str(p.relative_to(root)):hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(root.rglob('*')) if p.is_file()}


def score(e,q,trace,control):
    mask=e['mask'];v=errors(q[mask],e['ref'][mask]);n=len(v)
    rmse=np.sqrt(np.mean(v*v,axis=0));angles=euler_error(euler(q[mask]),euler(e['ref'][mask]));rpy=np.sqrt(np.mean(angles*angles,axis=0))
    row=dict(dataset=e['dataset'],recording=e['name'],category=e['category'],n=n,
             **dict(zip(KEYS,map(float,[*rmse,*rpy]))),total_p95_deg=float(np.percentile(v[:,0],95)),
             total_max_deg=float(v[:,0].max()),quaternion_norm_max_error=float(np.abs(np.linalg.norm(q,axis=1)-1).max()),
             bias_max_deg_s=float(np.rad2deg(np.abs(trace[:,:3]).max())),rest_fraction=float(trace[:,3].mean()),
             heading_fraction=float(trace[:,5].mean()),startup_initialized=bool(trace[:,4].any()),
             gyro_noise_changed=bool(np.any(trace[:,8:11]!=trace[0,8:11])),mag_noise_changed=bool(np.any(trace[:,11:14]!=trace[0,11:14])))
    for label,indices in zip(['first','middle','last'],np.array_split(np.arange(n),3)):
        for k,value in zip(KEYS[:3],np.sqrt(np.mean(v[indices]**2,axis=0))):row[label+'_'+k]=float(value)
    if control is None:
        row.update(prediction_bitwise_equal=True,max_quaternion_component_delta=0.)
        rest=trace[:,3].astype(bool);disturbed=trace[:,7].astype(bool)
    else:
        row.update(prediction_bitwise_equal=bool(np.array_equal(q,control['q'])),
                   max_quaternion_component_delta=float(np.abs(q-control['q']).max()))
        rest=control['rest'];disturbed=control['disturbed']
    for label,condition in [('rest',rest),('moving',~rest),('clean_mag',~disturbed),('disturbed_mag',disturbed)]:
        selected=condition[mask];count=int(selected.sum());row[label+'_n']=count
        row[label+'_total_rmse_deg']=float(np.sqrt(np.mean(v[selected,0]**2))) if count else 0.
    return row


def aggregate(rows):
    result=[]
    for model in dict.fromkeys(r['variant'] for r in rows):
        for dataset in DATASETS:
            group=[r for r in rows if r['variant']==model and r['dataset']==dataset]
            if not group:continue
            n=sum(r['n'] for r in group)
            result.append(dict(dataset=dataset,variant=model,recordings=len(group),n=n,
                               **{k:float(np.sqrt(sum(r['n']*r[k]**2 for r in group)/n)) for k in KEYS},
                               exact_recordings=sum(r['prediction_bitwise_equal'] for r in group),
                               worst_record_total_rmse_deg=max(r['total_rmse_deg'] for r in group)))
    return result


def assess(rows,summary):
    controls={(r['dataset'],r['recording']):r for r in rows if r['variant']=='Baseline'}
    base={r['dataset']:r for r in summary if r['variant']=='Baseline'}
    decisions=[]
    for model in dict.fromkeys(r['variant'] for r in rows):
        if model=='Baseline':continue
        group=[r for r in rows if r['variant']==model];s=[r for r in summary if r['variant']==model]
        exact=all(r['prediction_bitwise_equal'] for r in group)
        epsilon=1e-5
        all_metrics_no_loss=all(r[k]<=base[r['dataset']][k]+epsilon for r in s for k in KEYS[:3])
        no_tail_loss=all(r['total_p95_deg']<=controls[r['dataset'],r['recording']]['total_p95_deg']+max(.02,.005*controls[r['dataset'],r['recording']]['total_p95_deg']) for r in group)
        no_record_harm=all(r['total_rmse_deg']<=controls[r['dataset'],r['recording']]['total_rmse_deg']+max(.05,.01*controls[r['dataset'],r['recording']]['total_rmse_deg']) for r in group)
        thirds_no_loss=True
        for d in DATASETS:
            dg=[r for r in group if r['dataset']==d];n=sum(r['n'] for r in dg)
            for part in ['first','middle','last']:
                key=part+'_total_rmse_deg'
                a=np.sqrt(sum(r['n']*r[key]**2 for r in dg)/n)
                b=np.sqrt(sum(r['n']*controls[r['dataset'],r['recording']][key]**2 for r in dg)/n)
                if a>b+.01:thirds_no_loss=False
        decisions.append(dict(variant=model,recordings=len(group),exact_recordings=sum(r['prediction_bitwise_equal'] for r in group),
                              exact=exact,all_dataset_metrics_no_loss=all_metrics_no_loss,no_record_harm=no_record_harm,
                              no_tail_loss=no_tail_loss,thirds_no_loss=thirds_no_loss,
                              accuracy_candidate=all_metrics_no_loss and no_record_harm and no_tail_loss and thirds_no_loss,
                              policy='Candidate only; API/persistence/guards and combined replay must also pass before deletion'))
    return decisions


def charts(out,summary):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    for d in DATASETS:
        folder=out/d/'error';folder.mkdir(parents=True,exist_ok=True)
        base=next(r for r in summary if r['variant']=='Baseline' and r['dataset']==d)
        group=[r for r in summary if r['variant'] not in ['Baseline','Full'] and r['dataset']==d]
        for key in KEYS[:3]:
            values=[100*(r[key]/base[key]-1) for r in group];names=[r['variant'] for r in group]
            fig,ax=plt.subplots(figsize=(12,max(6,len(group)*.30)))
            bars=ax.barh(names,values,color=['#c44e52' if x>1e-5 else '#55a868' if x < -1e-5 else '#888888' for x in values])
            ax.bar_label(bars,fmt='%+.2f%%',padding=3,fontsize=8);ax.axvline(0,color='black',lw=.7)
            ax.invert_yaxis();ax.set_xlabel('Change vs baseline (%); lower is better');ax.set_title(d+' / '+key)
            ax.margins(x=.2);ax.grid(axis='x',alpha=.2);fig.tight_layout();fig.savefig(folder/(key+'.png'),dpi=150);plt.close(fig)


def main():
    from component_variants import VARIANTS,DESCRIPTIONS,instrument
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,default=ROOT/'Results/component_audit')
    p.add_argument('--cache',type=Path,default=ROOT/'Results/archive/vqf_paper_subset_scale3')
    p.add_argument('--jobs',type=int,default=4)
    p.add_argument('--resume',action='store_true')
    p.add_argument('--source-root',type=Path,default=ROOT,help='Pre-pruning source to instrument; saved snapshots allow exact replay after cleanup')
    p.add_argument('--evaluate-source',type=Path,help='Evaluate a combined pruned source against this completed frozen audit')
    p.add_argument('--variants',nargs='+',help='Optional subset; always include Full; Baseline is automatically replayed')
    a=p.parse_args();out=a.output.resolve();out.mkdir(parents=True,exist_ok=True)
    manifest_path=out/'manifest.json';original=out/'source/original';experiment=out/'source/instrumented'
    if a.evaluate_source and (not a.resume or not manifest_path.exists()):
        p.error('--evaluate-source requires --resume and an existing frozen audit')
    if manifest_path.exists() and not a.resume:p.error('Choose a new output or --resume for this frozen snapshot')
    if not manifest_path.exists():
        snapshot(a.source_root.resolve(),original);snapshot(original,experiment)
        try:instrument(experiment)
        except AssertionError as error:
            p.error(str(error)+'; use --source-root Results/component_audit/source/original to replay the pre-pruning estimator')
        shutil.copy2(ROOT/'config/config.conf',out/'config.conf')
        manifest=dict(protocol='Paired individual component ablation, all149 frozen VQF-paper references/masks, same numeric config and fresh filter per record. Instrument only copied sources.',
                      datasets={'broad':39,'oxiod':71,'repoimu':21,'sassari':18},variants=VARIANTS,descriptions=DESCRIPTIONS,
                      config_sha256=hashlib.sha256((out/'config.conf').read_bytes()).hexdigest(),
                      original_source_sha256=hash_sources(original),instrumented_source_sha256=hash_sources(experiment),
                      selection_rule='Retain unless every dataset total/heading/tilt RMSE <= baseline+1e-5 degrees, no per-record increase above max(.05deg,1%), no p95 increase above max(.02deg,.5%), and each evaluation third pooled total <=baseline+.01deg. Then require real resource benefit and preserve API/persistence; replay combined candidate.',
                      exclusions='Do not remove Joseph update, SO3/reset math, covariance symmetry, quaternion normalization, finite/dt/unit-vector guards, magnetic freshness/horizontal guards or calibration persistence just for unchanged benchmark RMSE.',
                      limitation='Internal ablation using already-seen data, not independent generalization evidence; untested behavior and public API remain protected.')
        manifest_path.write_text(json.dumps(manifest,indent=2))
    else:
        manifest=json.loads(manifest_path.read_text())
        if hash_sources(original)!=manifest['original_source_sha256'] or hash_sources(experiment)!=manifest['instrumented_source_sha256']:raise ValueError('Snapshot sources changed')
    (out/'bin').mkdir(exist_ok=True);config=out/'config.conf'
    entries=load_cache(a.cache.resolve())
    if {d:sum(e['dataset']==d for e in entries) for d in DATASETS}!=manifest['datasets']:raise ValueError('Dataset count mismatch')
    for e in entries:
        e['ref_angles']=None
        # Cache baseline predictions AND grouping masks; no variant defines its own evaluation groups.
        e['baseline_file']=out/'baseline_predictions'/e['dataset']/(e['name']+'.npz')
    table=out/'metrics_per_recording.csv';rows=[]
    if a.resume and table.exists():
        with table.open() as f:
            import csv
            for row in csv.DictReader(f):
                for k,v in list(row.items()):
                    if k in ['dataset','recording','category','variant']:continue
                    if v in ['True','False']:row[k]=v=='True'
                    else:row[k]=float(v)
                rows.append(row)
    variants={'Baseline':{},**{k:v for k,v in VARIANTS.items() if not a.variants or k in a.variants or k=='Full'}}
    if a.evaluate_source:
        pruned=out/'source/pruned';snapshot(a.evaluate_source.resolve(),pruned)
        manifest['pruned_source_sha256']=hash_sources(pruned)
        manifest['combined_candidate']='Motion KF and compensation bypass only with gravity low-pass; remove duplicate R writes, impossible gain-projection branch, unused bias constants. Preserve raw-gravity/standalone behavior.'
        manifest_path.write_text(json.dumps(manifest,indent=2))
        variants={'Pruned':{}}
    for variant,flags in variants.items():
        existing=[r for r in rows if r['variant']==variant]
        if len(existing)==149 and all(e['baseline_file'].exists() for e in entries):
            print('SKIP '+variant,flush=True);continue
        if existing:rows=[r for r in rows if r['variant']!=variant]
        source=pruned if variant=='Pruned' else original if variant=='Baseline' else experiment
        lib=compile_variant(source,out/'bin'/(variant+'.so'),flags)
        started=time.perf_counter()
        def evaluate(e):
            q,t=run_variant(lib,config,e)
            control=None
            if variant=='Baseline':
                e['baseline_file'].parent.mkdir(parents=True,exist_ok=True)
                np.savez_compressed(e['baseline_file'],q=q,rest=t[:,3].astype(bool),disturbed=t[:,7].astype(bool))
            else:
                with np.load(e['baseline_file']) as f:control={k:f[k].copy() for k in f.files}
            row=dict(variant=variant,**score(e,q,t,control))
            if variant=='Full' and not row['prediction_bitwise_equal']:raise AssertionError('Instrumentation changed the Full baseline: '+e['name'])
            return row
        with ThreadPoolExecutor(max_workers=a.jobs) as pool:current=list(pool.map(evaluate,entries))
        rows.extend(current);write_table(table,rows)
        summary=aggregate(rows);write_table(out/'summary.csv',summary)
        write_table(out/'decisions.csv',assess(rows,summary))
        print(variant,round(time.perf_counter()-started,2),'s',
              [(r['dataset'],round(r['total_rmse_deg'],5),r['exact_recordings']) for r in summary if r['variant']==variant],flush=True)
    summary=aggregate(rows);charts(out,summary)
    for d in DATASETS:
        folder=out/d;folder.mkdir(exist_ok=True)
        selected=[r for r in rows if r['dataset']==d]
        write_table(folder/'errors.log',selected)
    print('COMPLETE '+str(out),flush=True)

if __name__=='__main__':main()
