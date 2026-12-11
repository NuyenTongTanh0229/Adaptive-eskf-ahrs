#!/usr/bin/env python3
"""Separate dataset adapters, causal proposed/VQF replay, reproducible reports."""
import argparse
import ctypes as C
import csv
import hashlib
import json
import subprocess
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE/'common'))
from comparison_metrics import errors, align_heading
from results import save_recording, finish_report
from resume import assert_compatible
from app_broad import dataset as broad
from app_oxiod import dataset as oxiod
from app_repoimu import dataset as repoimu
from app_sassari import dataset as sassari


def build(proposed_revision='current', output=None):
    out = ROOT/'build/experiments'; out.mkdir(parents=True, exist_ok=True)
    sources = ['src/core/Eskf.c', 'src/core/adaptive_noise.c',
               'src/config/fusion_options.c', 'src/math/utils_math.c',
               'src/pipeline/fusion_pipeline.c', 'src/pipeline/fusion_calibration.c',
               'app/run_experiment/common/options_file.c', 'app/run_experiment/common/proposed_batch.c']
    if proposed_revision=='current':
        subprocess.run(['cc', '-O3', '-shared', '-fPIC', '-std=c11',
                        *['-I'+str(ROOT/p) for p in ['src','src/core','src/math','src/config','src/pipeline',
                                                   'app/run_experiment/common']],
                        *[str(ROOT/p) for p in sources], '-lm', '-o', str(out/'proposed.so')], check=True)
        proposed=C.CDLL(str(out/'proposed.so'))
    else:
        from historical_build import build as build_historical
        proposed=build_historical(ROOT,HERE,output,proposed_revision)
    subprocess.run(['c++', '-O3', '-shared', '-fPIC', '-std=c++11', '-I'+str(ROOT/'vqf/vqf/cpp'),
                    str(HERE/'common/vqf_online.cpp'), str(ROOT/'vqf/vqf/cpp/vqf.cpp'),
                    '-o', str(out/'vqf.so')], check=True)
    return proposed, C.CDLL(str(out/'vqf.so'))


def ptr(x):
    return x.ctypes.data_as(C.c_void_p)


def predict(data, libs, config):
    time = data['time']; n = len(time)
    dt = np.ascontiguousarray(np.r_[np.median(np.diff(time)), np.diff(time)])
    acc, gyro, mag = [np.ascontiguousarray(data[k], dtype=np.float64) for k in ['acc','gyro','mag']]
    fresh = np.ascontiguousarray(data['fresh'], dtype=np.uint8)
    proposed = np.empty((n, 4))
    f = libs[0].run_proposed
    f.argtypes = [C.c_char_p, C.c_ulong]+[C.c_void_p]*6
    result = f(str(config).encode(), n, *map(ptr, [dt, acc, gyro, mag, fresh, proposed]))
    if result: raise ValueError(f'Proposed replay failed: {result}; check revision/config compatibility')
    # VQF accepts fixed-rate sampling. Reject irregular streams instead of hiding timing differences.
    if not np.allclose(dt, np.median(dt), rtol=.02, atol=1e-6):
        raise ValueError('Nonuniform timestamps: VQF fixed-rate comparison needs explicit resampling')
    q = np.empty((n,4)); bias = np.empty((n,3)); sigma = np.empty(n)
    rest = np.empty(n, dtype=np.bool_); disturbed = np.empty(n, dtype=np.bool_)
    fresh_times = time[fresh.astype(bool)]
    mag_dt = float(np.median(np.diff(fresh_times))) if len(fresh_times)>1 else float(np.median(dt))
    g = libs[1].run_vqf_mode
    g.argtypes = [C.c_int,C.c_double,C.c_double,C.c_ulong]+[C.c_void_p]*9
    g(9, float(np.median(dt)), mag_dt, n, *map(ptr,[gyro, np.ascontiguousarray(acc*9.81),mag,
                                                               fresh,q,bias,sigma,rest,disturbed]))
    return {'Proposed': proposed, 'VQF': q}


def prepare(data):
    n = len(data['time'])
    if n<100 or not np.all(np.diff(data['time'])>0): raise ValueError('Invalid sample timeline')
    for k in ['acc','gyro','mag']:
        if data[k].shape!=(n,3) or not np.isfinite(data[k]).all(): raise ValueError('Invalid sensor '+k)
    if np.any(np.linalg.norm(data['acc'],axis=1)<1e-8): raise ValueError('Zero acceleration')
    data['valid'] = np.isfinite(data['ref']).all(axis=1)&(np.linalg.norm(data['ref'],axis=1)>1e-8)
    data['ref'][data['valid']] /= np.linalg.norm(data['ref'][data['valid']],axis=1)[:,None]
    data.setdefault('fresh', np.r_[True,np.any(np.diff(data['mag'],axis=0)!=0,axis=1)])
    data['fresh'] &= np.linalg.norm(data['mag'],axis=1)>1e-8
    return data


def rotation(q):
    return Rotation.from_quat(q[:,[1,2,3,0]])


def register(q, ref, mask):
    # Frozen world-frame transform, fitted only on a held-out calibration prefix.
    offset = (rotation(ref[mask])*rotation(q[mask]).inv()).mean()
    return (offset*rotation(q)).as_quat()[:,[3,0,1,2]], offset.as_quat().tolist()


def write_csv(path, rows):
    if not rows: return
    with path.open('w', newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)


def run_recording(dataset, entry, out, libs, config, prefix):
    roots = {'broad':'broad','oxiod':'Oxford Inertial Odometry Dataset','repoimu':'RepoIMU','sassari':'Sassari'}
    root=ROOT/'data'/roots[dataset]
    if dataset=='sassari':
        p,s=entry;data=sassari.load(p,s);name=p.stem+'_'+s
    else:
        p=entry;name='__'.join(p.relative_to(root).with_suffix('').parts)
        data=oxiod.load(p,root) if dataset=='oxiod' else {'broad':broad,'repoimu':repoimu}[dataset].load(p)
    data=prepare(data);time=data['time'];meta=data['meta'];meta['source']=str(p.relative_to(ROOT))
    prefix = min(prefix, .2*float(time[-1]))
    if prefix<1: raise ValueError('Recording too short for calibration')
    if dataset in ('oxiod','repoimu'):
        adapter=oxiod if dataset=='oxiod' else repoimu
        data['ref'],meta['mount_registration']=adapter.mount_reference(data,prefix)
        data['valid']=np.isfinite(data['ref']).all(axis=1)
    predictions=predict(data,libs,config)
    calibration=data['valid']&(time<prefix)
    if 'mount_registration' in meta:
        # Reference poses used to fit a world/heading correction must also originate within the prefix.
        calibration &= (time-meta['mount_registration'].get('reference_time_offset_s',0))<prefix
    if dataset!='broad' and calibration.sum()<20: raise ValueError('Insufficient calibration reference')
    offsets={}
    # BROAD already provides absolute ENU; other datasets have arbitrary optical world frames.
    for k,q in predictions.items():
        if dataset=='oxiod':
            predictions[k],offsets[k]=align_heading(q,data['ref'],time,calibration,prefix)
        elif dataset!='broad': predictions[k],offsets[k]=register(q,data['ref'],calibration)
    mask=data['valid']&(time>=prefix)
    if not mask.any():raise ValueError('No evaluation samples')
    meta.setdefault('native_source_samples',meta.get('source_samples',len(time)))
    meta.update(calibration_seconds=prefix,
                world_registration_method='Heading only around world +Z' if dataset=='oxiod' else ('None (absolute ENU)' if dataset=='broad' else 'Full world rotation on prefix'),
                **({'heading_registration_deg':offsets} if dataset=='oxiod' else {'world_registration_xyzw':offsets}),
                evaluation_samples=int(mask.sum()),source_samples=len(time))
    return save_recording(out,dataset,name,time,data['ref'],predictions,mask,prefix,meta)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--selection',choices=['all','vqf-paper'],default='vqf-paper',help='Select all eligible recordings or the VQF paper section 3.1 subsets')
    parser.add_argument('--dataset',choices=['all','broad','oxiod','repoimu','sassari'],default='all')
    parser.add_argument('--resume',action='store_true',help='Keep completed recordings and retry failures with the same config')
    parser.add_argument('--limit',type=int,help='Limit recordings per dataset for smoke runs only')
    parser.add_argument('--output',type=Path,default=ROOT/'Results/experiments')
    parser.add_argument('--config',type=Path,help='Defaults to current config or the historical tau=1 profile')
    parser.add_argument('--proposed-revision',choices=['current','0ebbbc5'],default='current')
    parser.add_argument('--calibration-seconds',type=float,default=30.)
    args=parser.parse_args()
    if not np.isfinite(args.calibration_seconds) or args.calibration_seconds<=0: parser.error('Calibration duration must be positive')
    out=args.output.resolve();out.mkdir(parents=True,exist_ok=True)
    if (out/'manifest.json').exists() and not args.resume:parser.error('Output already contains a run; choose a new --output or --resume')
    if args.proposed_revision!='current' and args.config is None:
        config=out/'historical_config.conf'
        config.write_bytes(subprocess.check_output(['git','show',args.proposed_revision+':config/broad_enu_filtered.conf'],cwd=ROOT))
    else:
        config=(args.config or ROOT/'config/config.conf').resolve()
    if args.resume and (out/'config.conf').read_bytes()!=config.read_bytes():
        parser.error('Resume requires the identical config snapshot')
    if args.resume:
        previous=json.loads((out/'manifest.json').read_text())
        if previous.get('selection','all')!=args.selection:
            parser.error('Resume requires the same recording selection profile')
        if previous.get('proposed_revision','current')!=args.proposed_revision:
            parser.error('Resume requires the same Proposed revision')
    (out/'config.conf').write_bytes(config.read_bytes())
    manifest=dict(command=sys.argv,config_sha256=hashlib.sha256(config.read_bytes()).hexdigest(),
                  baseline='Causal VQF default parameters, 9D',
                  proposed_revision=args.proposed_revision,selection=args.selection,
                  proposed=('Current src without auxiliary motion acceleration' if args.proposed_revision=='current' else 'Historical 0ebbbc5 with documented function-name repair')+', fresh context per recording',
                  aggregation='Sample-weighted RMSE (sqrt(sum(n*RMSE^2)/sum(n)))',
                  calibration_seconds=args.calibration_seconds,limit=args.limit,
                  source_sha256={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest()
                                 for folder in ([ROOT/'src'] if args.proposed_revision=='current' else [])+[HERE,ROOT/'vqf/vqf/cpp']
                                 for p in sorted(folder.rglob('*')) if p.suffix in ['.c','.h','.cpp','.hpp','.py','.def']})
    if args.resume:
        try:assert_compatible(previous,manifest)
        except ValueError as error:parser.error(str(error))
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2))
    libs=build(args.proposed_revision,out)
    if args.proposed_revision!='current':
        manifest['historical_build']='historical_build.json'
        manifest['proposed_source_snapshot']='source/src'
        manifest['proposed_revision_full']=json.loads((out/'historical_build.json').read_text())['revision']
        (out/'manifest.json').write_text(json.dumps(manifest,indent=2))
    rows=[];failures=[];exclusions=[]
    if args.resume and (out/'metrics_per_recording.csv').exists():
        rows=list(csv.DictReader((out/'metrics_per_recording.csv').open()))
        for row in rows:
            for key in row:
                if key=='n':row[key]=int(row[key])
                elif key.endswith('_deg'):row[key]=float(row[key])
    pairs={}
    for row in rows:pairs.setdefault((row['dataset'],row['recording']),set()).add(row['model'])
    completed={key for key,models in pairs.items() if models=={'Proposed','VQF'}}
    if args.resume and any('roll_rmse_deg' not in r for r in rows):
        parser.error('Legacy output layout: export it with export_results.py into a new folder first')
    selections={
        'broad':sorted((ROOT/'data/broad/data_mat').glob('*.mat')),
        'oxiod':oxiod.recordings(ROOT/'data/Oxford Inertial Odometry Dataset'),
        'repoimu':repoimu.recordings(ROOT/'data/RepoIMU'),
        'sassari':sassari.recordings(ROOT/'data/Sassari')}
    from dataset_selection import select
    selections,selection_exclusions=select(selections,args.selection)
    (out/'selection_exclusions.json').write_text(json.dumps(selection_exclusions,indent=2))
    if args.selection=='vqf-paper':
        paper=Path('/home/thanhnt/Documents/IMU/Doc/vqf.pdf')
        selection_info=dict(profile='vqf-paper',source='VQF manuscript section 3.1, pages 7-8',
            paper=str(paper),paper_sha256=hashlib.sha256(paper.read_bytes()).hexdigest() if paper.exists() else None,
            available_selected_recordings={k:len(v) for k,v in selections.items()},
            missing_datasets={'TUM VI':{'trials':6,'subset':'room only'},'EuRoC MAV':{'trials':6,'subset':'Vicon room only'}},
            note='Recording selection follows paper; current 9D filter/config/scoring protocol, not a reproduction of every published experiment')
        (out/'paper_selection.json').write_text(json.dumps(selection_info,indent=2))
    selected=selections if args.dataset=='all' else {args.dataset:selections[args.dataset]}
    (out/'dataset_inventory.json').write_text(json.dumps({
        'selected_recordings':{k:len(v) for k,v in selected.items()},
        'oxiod_all_synchronized_imu_files':len(list((ROOT/'data/Oxford Inertial Odometry Dataset').glob('**/syn/imu*.csv'))),
        'oxiod_selected_vicon_pairs':len(selections['oxiod']),
        'oxiod_policy':'Exclude large scale Tango and recordings without synchronized Vicon pair'
    },indent=2))
    for dataset,entries in selected.items():
        for entry in entries[:args.limit] if args.limit else entries:
            source=entry[0] if isinstance(entry,tuple) else entry
            data_root=ROOT/'data'/{'broad':'broad','oxiod':'Oxford Inertial Odometry Dataset','repoimu':'RepoIMU','sassari':'Sassari'}[dataset]
            record_name=source.stem+'_'+entry[1] if isinstance(entry,tuple) else '__'.join(source.relative_to(data_root).with_suffix('').parts)
            if (dataset,record_name) in completed:continue
            print(f'[{dataset}] {entry}',flush=True)
            try: rows.extend(run_recording(dataset,entry,out,libs,out/'config.conf',args.calibration_seconds))
            except Exception as e:
                item=dict(dataset=dataset,recording=str(entry),reason=str(e))
                if str(e).startswith('No optical ground truth'):
                    exclusions.append(item);print(f'  EXCLUDED: {e}',flush=True)
                else:
                    failures.append(item);print(f'  FAILED: {e}',flush=True)
            write_csv(out/'metrics_per_recording.csv',rows)
            (out/'failures.json').write_text(json.dumps(failures,indent=2))
            (out/'exclusions.json').write_text(json.dumps(exclusions,indent=2))
    finish_report(out,rows,manifest,failures,exclusions)
    print(f'Done: {len(rows)//2} recordings; {len(failures)} failures; {len(exclusions)} excluded; {out}',flush=True)
    return bool(failures)

if __name__=='__main__':sys.exit(main())
