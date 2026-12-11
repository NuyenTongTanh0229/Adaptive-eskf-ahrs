#!/usr/bin/env python3
"""Bounded config selection on a fixed OxIOD development split, with separate validation and dataset guards."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import ctypes as C
import hashlib
import json
from pathlib import Path
import re
import sys
import numpy as np
from run import ROOT,HERE,build,prepare,ptr,register,write_csv
from common.comparison_metrics import errors,align_heading
from app_broad import dataset as broad
from app_oxiod import dataset as oxiod
from app_repoimu import dataset as repoimu
from app_sassari import dataset as sassari


def development(relative):
    category,session=relative.parts[:2]
    if category in ('running','slow walking'):return int(relative.stem[3:])%2==1
    return session in ({'data1','data3','data5'} if category=='handheld' else {'data1'})


def changed(text,values):
    for key,value in values.items():
        pattern=r'^'+re.escape(key)+r'\s*=.*$'
        if not re.search(pattern,text,re.M):raise ValueError('Unknown config key: '+key)
        text=re.sub(pattern,key+' = '+str(value),text,flags=re.M)
    return text


def load_cache(cache):
    entries=[]
    for path in sorted(cache.glob('*/*/predictions.npz')):
        dataset=path.parent.parent.name;name=path.parent.name
        metadata=json.loads((path.parent/'metadata.json').read_text());source=ROOT/metadata['source']
        if dataset=='oxiod':data=oxiod.load(source,ROOT/'data/Oxford Inertial Odometry Dataset')
        elif dataset=='broad':data=broad.load(source)
        elif dataset=='repoimu':data=repoimu.load(source)
        else:data=sassari.load(source,metadata['sensor'])
        data=prepare(data)
        with np.load(path) as saved:
            time=saved['time_s'].copy();ref=saved['ground_truth'].copy();mask=saved['evaluation_mask'].copy()
        valid=np.isfinite(ref).all(axis=1)&(np.linalg.norm(ref,axis=1)>1e-8)
        prefix=metadata['calibration_seconds'];lag=metadata.get('mount_registration',{}).get('reference_time_offset_s',0)
        fit=valid&(time<prefix)&((time-lag)<prefix)
        relative=source.relative_to(ROOT/'data/Oxford Inertial Odometry Dataset') if dataset=='oxiod' else None
        split=('dev' if development(relative) else 'validation') if relative else 'guard'
        dt=np.ascontiguousarray(np.r_[np.median(np.diff(time)),np.diff(time)])
        entries.append(dict(dataset=dataset,name=name,category=relative.parts[0] if relative else dataset,split=split,
                            time=time,ref=ref,mask=mask,fit=fit,prefix=prefix,
                            arrays=[dt,*[np.ascontiguousarray(data[k],dtype=np.float64) for k in ['acc','gyro','mag']],
                                    np.ascontiguousarray(data['fresh'],dtype=np.uint8)]))
    return entries


def summarize(rows):
    n=sum(r['n'] for r in rows)
    result={k:float(np.sqrt(sum(r['n']*r[k]**2 for r in rows)/n)) for k in ['total_rmse_deg','heading_rmse_deg','tilt_rmse_deg']}
    categories={c:float(np.sqrt(sum(r['n']*r['total_rmse_deg']**2 for r in rows if r['category']==c)/sum(r['n'] for r in rows if r['category']==c))) for c in sorted({r['category'] for r in rows})}
    result.update(category_balanced_rmse_deg=float(np.sqrt(np.mean(np.array(list(categories.values()))**2))),categories=categories,recordings=len(rows))
    return result


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,default=ROOT/'Results/config_tuning')
    parser.add_argument('--cache',type=Path,default=ROOT/'Results/archive/vqf_paper_subset_scale3')
    parser.add_argument('--jobs',type=int,default=4)
    args=parser.parse_args();out=args.output.resolve()
    if out.exists():parser.error('Choose a new output folder')
    out.mkdir(parents=True);(out/'candidates').mkdir()
    base=(ROOT/'config/config.conf').read_text();(out/'baseline.conf').write_text(base)
    entries=load_cache(args.cache)
    dev=[e for e in entries if e['split']=='dev'];validation=[e for e in entries if e['split']=='validation'];guards=[e for e in entries if e['split']=='guard']
    if (len(dev),len(validation),len(guards))!=(40,31,78):raise ValueError('Unexpected fixed split counts')
    write_csv(out/'split.csv',[dict(dataset=e['dataset'],recording=e['name'],category=e['category'],split=e['split']) for e in entries])
    protocol=dict(dev=40,validation=31,guards=78,selection_metric='Category-balanced pooled SO(3) RMSE on dev only',
                  dev_tilt_limit='<= baseline*1.05',category_limit='<= baseline*1.15 + 0.25 deg',
                  guard_limit='Each other dataset <= baseline*1.05 + 0.02 deg',validation_rule='Final candidate only: SO(3) improves and tilt <=baseline*1.05',
                  limit='Internal config-selection validation; all data seen in earlier baseline reports; running/slow-walking split within one session',
                  baseline_sha256=hashlib.sha256(base.encode()).hexdigest())
    (out/'protocol.json').write_text(json.dumps(protocol,indent=2))
    proposed,_=build();f=proposed.run_proposed;f.argtypes=[C.c_char_p,C.c_ulong]+[C.c_void_p]*6
    all_rows=[];ranking=[];values_by_id={};dev_results={}
    def evaluate(config,selection,candidate):
        def run(e):
            q=np.empty((len(e['time']),4));code=f(str(config).encode(),len(q),*map(ptr,[*e['arrays'],q]))
            if code:raise ValueError(f'{candidate}/{e["name"]}: filter failed {code}')
            if e['dataset']=='oxiod':q,_=align_heading(q,e['ref'],e['time'],e['fit'],e['prefix'])
            elif e['dataset']!='broad':q,_=register(q,e['ref'],e['fit'])
            v=np.sqrt(np.mean(errors(q[e['mask']],e['ref'][e['mask']])**2,axis=0))
            return dict(candidate=candidate,dataset=e['dataset'],recording=e['name'],category=e['category'],split=e['split'],n=int(e['mask'].sum()),
                        total_rmse_deg=float(v[0]),heading_rmse_deg=float(v[1]),tilt_rmse_deg=float(v[2]))
        with ThreadPoolExecutor(max_workers=args.jobs) as pool:rows=list(pool.map(run,selection))
        all_rows.extend(rows);write_csv(out/'evaluations.csv',all_rows)
        return rows
    base_dev=summarize(evaluate(out/'baseline.conf',dev,'baseline'))
    def candidate(changes,name):
        config=out/'candidates'/(name+'.conf');config.write_text(changed(base,changes));values_by_id[name]=changes
        score=summarize(evaluate(config,dev,name));dev_results[name]=score
        eligible=score['tilt_rmse_deg']<=base_dev['tilt_rmse_deg']*1.05 and all(score['categories'][c]<=base_dev['categories'][c]*1.15+.25 for c in score['categories'])
        ranking.append(dict(candidate=name,dev_eligible=eligible,**{k:v for k,v in score.items() if k!='categories'},changes=json.dumps(changes,sort_keys=True)))
        write_csv(out/'ranking_dev.csv',sorted(ranking,key=lambda r:r['category_balanced_rmse_deg']))
        print(name,'dev total',round(score['total_rmse_deg'],4),'balanced',round(score['category_balanced_rmse_deg'],4),'eligible',eligible,flush=True)
    # Bounded grid: change only heading observation uncertainty at first.
    number=0
    for prior in [.1,.01]:
        for model in [.1,.03,.01,.003]:
            for scale in [3.,1.]:
                number+=1
                candidate({'ekf.mag_initial_variance':prior,'ekf.mag_model_variance':model,'ekf.heading_tilt_noise_scale':scale},f'c{number:02d}')
    best=min([r for r in ranking if r['dev_eligible']],key=lambda r:r['category_balanced_rmse_deg'])
    best_changes=values_by_id[best['candidate']].copy()
    eligible=sorted([r for r in ranking if r['dev_eligible']],key=lambda r:r['category_balanced_rmse_deg'])
    base_guard_rows=evaluate(out/'baseline.conf',guards,'baseline')
    base_guards={d:summarize([r for r in base_guard_rows if r['dataset']==d]) for d in ['broad','repoimu','sassari']}
    winner=None;guard_audit=[]
    # Guard data participate in selection; validation never chooses among candidates.
    for row in eligible[:3]:
        name=row['candidate'];guard_rows=evaluate(out/'candidates'/(name+'.conf'),guards,name)
        gs={d:summarize([r for r in guard_rows if r['dataset']==d]) for d in base_guards}
        passed=all(gs[d]['total_rmse_deg']<=base_guards[d]['total_rmse_deg']*1.05+.02 for d in gs)
        guard_audit.append(dict(candidate=name,passed=passed,scores=gs))
        if passed:winner=name;break
    base_val=summarize(evaluate(out/'baseline.conf',validation,'baseline'))
    selected='baseline';val=None
    if winner:
        val=summarize(evaluate(out/'candidates'/(winner+'.conf'),validation,winner))
        if val['total_rmse_deg']<base_val['total_rmse_deg'] and val['tilt_rmse_deg']<=base_val['tilt_rmse_deg']*1.05:selected=winner
    chosen=out/'baseline.conf' if selected=='baseline' else out/'candidates'/(selected+'.conf')
    (out/'selected.conf').write_bytes(chosen.read_bytes())
    report=dict(selected=selected,changes=values_by_id.get(selected,{}),baseline_dev=base_dev,selected_dev=dev_results.get(selected,base_dev),
                baseline_validation=base_val,candidate_validation=val,guard_checks=guard_audit,baseline_guards=base_guards,
                validation_was_not_used_to_rank_candidates=True)
    (out/'selection.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2),flush=True)

if __name__=='__main__':main()
