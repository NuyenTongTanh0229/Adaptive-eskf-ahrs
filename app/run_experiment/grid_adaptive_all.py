#!/usr/bin/env python3
"""Grouped coordinate-grid search of 13 numeric ERF parameters, with motion bias enabled."""
import os
os.environ.setdefault('OPENBLAS_NUM_THREADS','1')
os.environ.setdefault('OMP_NUM_THREADS','1')
import argparse,csv,ctypes as C,hashlib,json,re,shutil,subprocess,sys,time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import numpy as np

GRID={'adaptive.bias_sigma_rest': [0.00025, 0.0005, 0.001],
 'adaptive.mag_new_min_gyro': [0.25, 0.5, 1.0],
 'adaptive.bias_process_sigma': [0.001, 0.002, 0.004],
 'adaptive.mag_norm_threshold': [0.15, 0.3, 0.45],
 'adaptive.mag_dip_threshold': [0.15, 0.3, 0.5],
}

GRID.update({
 'ekf.gyro_floor': [0.00025,0.001,0.002],
 'ekf.accel_floor': [0.01,0.04,0.08],
 'ekf.mag_floor': [0.025,0.1,0.2],
 'ekf.init_P': [0.001,0.01,0.1],
 'ekf.heading_tilt_noise_scale': [1.0,3.0,6.0],
 'bias.mag_norm_rel_tolerance': [0.025,0.05,0.1],
 'bias.sigma_init': [0.0045,0.009,0.018],
})

def write_csv(path,rows):
 if not rows:return
 with Path(path).open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)

def main():
 p=argparse.ArgumentParser(description=__doc__)
 p.add_argument('--root',type=Path,default=Path(__file__).resolve().parents[2])
 p.add_argument('--output',type=Path,required=True)
 p.add_argument('--dataset',choices=['all','broad','oxiod','repoimu','sassari'],default='all')
 p.add_argument('--passes',type=int,default=2)
 p.add_argument('--jobs',type=int,default=4)
 a=p.parse_args();root=a.root.resolve();out=a.output.resolve()
 if out.exists():p.error('Choose a new output')
 if a.jobs<1 or a.passes<1:p.error('jobs and passes must be positive')
 out.mkdir(parents=True);(out/'candidates').mkdir()
 base=(root/'config/config.conf').read_text();(out/'baseline.conf').write_text(base)
 snapshot=out/'source'
 shutil.copytree(root/'src',snapshot/'src')
 shutil.copytree(root/'app/run_experiment/common',snapshot/'app/run_experiment/common',ignore=shutil.ignore_patterns('__pycache__','*.pyc'))
 shutil.copy2(Path(__file__).resolve(),out/'search_executed.py')
 sys.path.insert(0,str(root/'app/run_experiment'));import run as runner
 from dataset_selection import select
 from common.comparison_metrics import errors,align_heading
 selections={'broad':sorted((root/'data/broad/data_mat').glob('*.mat')),
 'oxiod':runner.oxiod.recordings(root/'data/Oxford Inertial Odometry Dataset'),
 'repoimu':runner.repoimu.recordings(root/'data/RepoIMU'),'sassari':runner.sassari.recordings(root/'data/Sassari')}
 selections,_=select(selections,'vqf-paper')
 if a.dataset!='all':selections={a.dataset:selections[a.dataset]}
 sources=['src/core/Eskf.c','src/core/adaptive_noise.c','src/config/fusion_options.c','src/math/utils_math.c',
 'src/pipeline/fusion_pipeline.c','src/pipeline/fusion_calibration.c','app/run_experiment/common/options_file.c','app/run_experiment/common/proposed_batch.c']
 subprocess.run(['cc','-O3','-shared','-fPIC','-std=c11',*['-I'+str(snapshot/x) for x in ['src','src/core','src/config','src/math','src/pipeline','app/run_experiment/common']],*[str(snapshot/x) for x in sources],'-lm','-o',str(out/'erf.so')],check=True)
 lib=C.CDLL(str(out/'erf.so'));lib.run_proposed.argtypes=[C.c_char_p,C.c_ulong]+[C.c_void_p]*6
 entries=[];started=time.monotonic()
 for ds,items in selections.items():
  data_root=root/'data'/{'broad':'broad','oxiod':'Oxford Inertial Odometry Dataset','repoimu':'RepoIMU','sassari':'Sassari'}[ds]
  for item in items:
   path,sensor=item if isinstance(item,tuple) else (item,None)
   data=runner.sassari.load(path,sensor) if ds=='sassari' else runner.oxiod.load(path,data_root) if ds=='oxiod' else {'broad':runner.broad,'repoimu':runner.repoimu}[ds].load(path)
   data=runner.prepare(data);t=data['time'];prefix=min(30.,.2*float(t[-1]))
   if ds in ['oxiod','repoimu']:
    adapter=runner.oxiod if ds=='oxiod' else runner.repoimu
    data['ref'],data['meta']['mount_registration']=adapter.mount_reference(data,prefix)
    data['valid']=np.isfinite(data['ref']).all(axis=1)
   lag=data['meta'].get('mount_registration',{}).get('reference_time_offset_s',0)
   fit=data['valid']&(t<prefix)&((t-lag)<prefix);mask=data['valid']&(t>=prefix)
   if not mask.any():raise ValueError('No evaluation samples: '+str(path))
   name=path.stem+'_'+sensor if sensor else '__'.join(path.relative_to(data_root).with_suffix('').parts)
   if ds=='broad':group=re.sub(r'_\d+s$','',re.sub(r'_[A-Z]$','',re.sub(r'^data_mat__\d+_','',name)))
   elif ds=='oxiod':group='__'.join(name.split('__')[:2])
   elif ds=='repoimu':group=name.split('_Trial')[0]
   else:group=name.split('_v5_')[0]
   arrays=[np.ascontiguousarray(np.r_[np.median(np.diff(t)),np.diff(t)]),*[np.ascontiguousarray(data[k],dtype=np.float64) for k in ['acc','gyro','mag']],np.ascontiguousarray(data['fresh'],dtype=np.uint8)]
   entries.append(dict(dataset=ds,name=name,group=group,time=t,ref=data['ref'],fit=fit,mask=mask,prefix=prefix,arrays=arrays))
  print('Loaded',ds,len(items),'recordings',flush=True)
 split=[]
 for ds in selections:
  groups=sorted({e['group'] for e in entries if e['dataset']==ds},key=lambda g:hashlib.sha256(('20261111/'+ds+'/'+g).encode()).hexdigest())
  held=set(groups[:max(1,round(.25*len(groups)))])
  for e in entries:
   if e['dataset']==ds:
    e['split']='validation' if e['group'] in held else 'development'
    split.append(dict(dataset=ds,recording=e['name'],group=e['group'],split=e['split'],evaluation_samples=int(e['mask'].sum())))
 write_csv(out/'splits.csv',split)
 initial={k:float(re.search(r'^'+re.escape(k)+r'\s*=\s*([^#\n]+)',base,re.M).group(1)) for k in GRID}
 for k in GRID:
  if initial[k] not in GRID[k]:GRID[k]=sorted(set([*GRID[k],initial[k]]))
 manifest=dict(method='Coordinate grid search over 13 numeric parameters; NOT exhaustive joint Cartesian grid',dataset=a.dataset,grid=GRID,passes=a.passes,jobs=a.jobs,
 objective='RMS of per-dataset SO(3) RMSE ratios to baseline on development groups; equal weight per dataset. Validation groups never select a candidate.',
 scoring='All valid samples after min(30s, 20% recording duration), sample-weighted per dataset. Prefix-only reference registration. Not movement-only BROAD mean-trial scoring.',
 limitations='Internal grouped validation, not pristine external test: datasets have been inspected before. Coordinate grid is order-dependent and cannot guarantee joint/global optimum.',
 config_sha256=hashlib.sha256(base.encode()).hexdigest(),source_sha256={str(p.relative_to(snapshot)):hashlib.sha256(p.read_bytes()).hexdigest() for p in snapshot.rglob('*') if p.is_file()},
 initial=initial,selection='vqf-paper',holdout='25% groups by fixed SHA256 ordering per dataset',command=sys.argv)
 (out/'manifest.json').write_text(json.dumps(manifest,indent=2))
 development=[e for e in entries if e['split']=='development'];validation=[e for e in entries if e['split']=='validation']
 print('Split:',len(development),'development,',len(validation),'validation',flush=True)
 evaluations=[];cache={};counter=0
 def text_config(values):
  text=base
  for k,v in values.items():text=re.sub(r'^'+re.escape(k)+r'\s*=.*$',k+' = '+format(v,'.12g'),text,flags=re.M)
  return text
 def run_one(config,e):
  n=len(e['time']);q=np.empty((n,4))
  code=lib.run_proposed(str(config).encode(),n,*map(runner.ptr,[*e['arrays'],q]))
  if code:raise RuntimeError(e['name']+' replay failed: '+str(code))
  if e['dataset']=='oxiod':q=align_heading(q,e['ref'],e['time'],e['fit'],e['prefix'])[0]
  elif e['dataset']!='broad':q=runner.register(q,e['ref'],e['fit'])[0]
  v=np.sqrt(np.mean(errors(q[e['mask']],e['ref'][e['mask']])**2,axis=0))
  return dict(dataset=e['dataset'],recording=e['name'],split=e['split'],n=int(e['mask'].sum()),total_rmse_deg=float(v[0]),heading_rmse_deg=float(v[1]),tilt_rmse_deg=float(v[2]))
 def summarize(rows):
  return {ds:float(np.sqrt(sum(r['n']*r['total_rmse_deg']**2 for r in rows if r['dataset']==ds)/sum(r['n'] for r in rows if r['dataset']==ds))) for ds in selections}
 with ThreadPoolExecutor(max_workers=a.jobs) as pool:
  def evaluate(values):
   nonlocal counter
   key=tuple(values[k] for k in GRID)
   if key in cache:return cache[key]
   cid=f'candidate_{counter:03d}';counter+=1;config=out/'candidates'/(cid+'.conf');config.write_text(text_config(values))
   rows=list(pool.map(lambda e:run_one(config,e),development));scores=summarize(rows)
   result=dict(candidate=cid,values=values.copy(),scores=scores,rows=rows,config=config)
   cache[key]=result
   if not evaluations:objective=1.
   else:objective=float(np.sqrt(np.mean([(scores[ds]/baseline['scores'][ds])**2 for ds in selections])))
   result['objective']=objective
   evaluations.append(dict(candidate=cid,objective=objective,**scores,parameters=json.dumps(values,sort_keys=True)))
   write_csv(out/'ranking.csv',evaluations)
   print(cid,'objective',round(objective,6),scores,'elapsed',round(time.monotonic()-started,1),flush=True)
   return result
  baseline=evaluate(initial);best=baseline
  for sweep in range(a.passes):
   previous=best['objective']
   for key,values in GRID.items():
    center=best
    for value in values:
     candidate=center['values'].copy();candidate[key]=value
     result=evaluate(candidate)
     if result['objective']<best['objective']-1e-6:best=result
   print('Completed sweep',sweep+1,'best',best['candidate'],best['objective'],flush=True)
   if best['objective']>=previous-1e-6:break
  (out/'best.conf').write_text(text_config(best['values']))
  rows=[]
  for label,candidate in [('baseline',baseline),('best_development',best)]:
   for r in candidate['rows']:rows.append(dict(model=label,**r))
   for r in pool.map(lambda e:run_one(candidate['config'],e),validation):rows.append(dict(model=label,**r))
  write_csv(out/'metrics_per_recording.csv',rows)
 summary=[]
 for phase in ['development','validation','all']:
  for label in ['baseline','best_development']:
   for ds in selections:
    group=[r for r in rows if r['model']==label and r['dataset']==ds and (phase=='all' or r['split']==phase)];n=sum(r['n'] for r in group)
    summary.append(dict(split=phase,model=label,dataset=ds,recordings=len(group),n=n,**{k:float(np.sqrt(sum(r['n']*r[k]**2 for r in group)/n)) for k in ['total_rmse_deg','heading_rmse_deg','tilt_rmse_deg']}))
 write_csv(out/'summary.csv',summary)
 result=dict(best_candidate=best['candidate'],unique_candidates=len(cache),development_objective=best['objective'],best_values=best['values'],baseline_values=initial)
 (out/'best.json').write_text(json.dumps(result,indent=2))
 print('DONE',json.dumps(result),flush=True)

if __name__=='__main__':main()
