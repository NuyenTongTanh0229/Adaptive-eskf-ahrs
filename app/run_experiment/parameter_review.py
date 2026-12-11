#!/usr/bin/env python3
"""Review fewer configuration parameters against the frozen current estimator."""
import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path
import re
import shutil
import numpy as np
from run import ROOT
from ablation import compile_variant,run_variant
from component_audit import snapshot,hash_sources,score,aggregate,assess,DATASETS
from tune_config import load_cache
from common.results import write_table


def edit(root,relative,before,after):
    p=root/relative;text=p.read_text()
    if text.count(before)!=1:raise ValueError(f'Expected unique anchor in {relative}: {before!r}')
    p.write_text(text.replace(before,after,1))


def remove_keys(root,keys):
    p=root/'src/config/fusion_option_fields.def'
    lines=p.read_text().splitlines()
    for key in keys:
        matches=[s for s in lines if s.startswith('OPTION_FLOAT('+key+',')]
        if len(matches)!=1:raise ValueError(key)
        lines.remove(matches[0])
    p.write_text('\n'.join(lines)+'\n')


def derive_qualification(root):
    remove_keys(root,['adaptive.rest_gyro_variance','adaptive.rest_accel_variance','adaptive.rest_mag_variance'])
    edit(root,'src/config/fusion_options.h','    /* Gate allowances are separate from sensor learning and measurement R. */\n    float rest_gyro_variance, rest_accel_variance, rest_mag_variance;\n','')
    for sensor in ['gyro','accel','mag']:
        edit(root,'src/core/filter_internal.h',f's->params.rest_{sensor}_variance',f'fmaxf(s->params.{sensor}_initial_variance,s->params.{sensor}_floor)')


def chi_motion_mag(root):
    remove_keys(root,['motion.mag_tolerance'])
    edit(root,'src/config/fusion_options.h','    float mag_tolerance;\n','')
    edit(root,'src/core/motion_accel.c','if (mn > 1e-6f && fabsf(ratio-1.0f) <= f->params.mag_tolerance) {',
         'if (mn > 1e-6f && (double)(ratio-1.0f)*(ratio-1.0f) <\n            CHI2_99_1D*2.0*f->mag_variance) {')


def chi_motion_startup(root):
    remove_keys(root,['motion.startup_gyro_norm_sq'])
    edit(root,'src/config/fusion_options.h','    float startup_gyro_norm_sq;\n','')
    edit(root,'src/core/motion_accel.c','fabsf(sample->accel_norm-1.0f) > ACCEL_MOTION_THRESHOLD || dot(gyro, gyro) > f->params.startup_gyro_norm_sq',
         '(double)(sample->accel_norm-1.0f)*(sample->accel_norm-1.0f) > CHI2_99_1D*f->accel_variance ||\n            (double)dot(gyro,gyro) > CHI2_99_3D*(f->gyro_variance+BIAS_SIGMA_INIT*BIAS_SIGMA_INIT)')


def chi_motion_gyro(root):
    remove_keys(root,['motion.startup_gyro_norm_sq'])
    edit(root,'src/config/fusion_options.h','    float startup_gyro_norm_sq;\n','')
    edit(root,'src/core/motion_accel.c','dot(gyro, gyro) > f->params.startup_gyro_norm_sq',
         '(double)dot(gyro,gyro) > CHI2_99_3D*(f->gyro_variance+BIAS_SIGMA_INIT*BIAS_SIGMA_INIT)')


def chi_field_excitation(root):
    remove_keys(root,['adaptive.mag_new_min_gyro'])
    edit(root,'src/config/fusion_options.h','    float mag_new_min_gyro;\n','')
    edit(root,'src/core/adaptive_noise.c','            if (sqrtf(dot3(s->gyro_lp,s->gyro_lp)) >= p->mag_new_min_gyro)\n                s->candidate_time += mag_dt;',
         '            double excitation=0;\n            for (int i=0;i<3;++i) {\n                double w=s->gyro_lp[i]-s->gyro_bias[i];\n                excitation+=w*w/(s->gyro_variance[i]+BIAS_SIGMA_INIT*BIAS_SIGMA_INIT);\n            }\n            if (excitation >= CHI2_99_3D) s->candidate_time += mag_dt;')

TRANSFORMS={'DerivedQualification':derive_qualification,'ChiMotionMag':chi_motion_mag,
            'ChiMotionStartup':chi_motion_startup,'ChiFieldExcitation':chi_field_excitation,
            'ChiMotionGyro':chi_motion_gyro}
REMOVED={'DerivedQualification':['adaptive.rest_gyro_variance','adaptive.rest_accel_variance','adaptive.rest_mag_variance'],
         'ChiMotionMag':['motion.mag_tolerance'],'ChiMotionStartup':['motion.startup_gyro_norm_sq'],
         'ChiFieldExcitation':['adaptive.mag_new_min_gyro'],'ChiMotionGyro':['motion.startup_gyro_norm_sq']}


def migrated(text,keys):
    return '\n'.join(s for s in text.splitlines() if s.split('=',1)[0].strip() not in keys)+'\n'


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,default=ROOT/'Results/parameter_simplification')
    p.add_argument('--cache',type=Path,default=ROOT/'Results/archive/vqf_paper_subset_scale3')
    p.add_argument('--jobs',type=int,default=4)
    p.add_argument('--combine',nargs='+',choices=list(TRANSFORMS),help='Replay an explicitly selected combined candidate from frozen baseline')
    p.add_argument('--only',nargs='+',choices=list(TRANSFORMS),help='Evaluate only selected individual candidates')
    p.add_argument('--production',action='store_true',help='Replay the current production source/config against the frozen baseline')
    a=p.parse_args();out=a.output.resolve();out.mkdir(parents=True,exist_ok=True)
    baseline=out/'source/baseline';manifest_path=out/'manifest.json'
    if not baseline.exists():
        snapshot(ROOT,baseline);shutil.copy2(ROOT/'config/config.conf',out/'baseline.conf')
        manifest=dict(baseline_sources=hash_sources(baseline),config_sha256=hashlib.sha256((out/'baseline.conf').read_bytes()).hexdigest(),
                      transforms=REMOVED,selection='Same149 records/sensors/frozen optical mounting/calibration/masks, no retuning',
                      policy='Same strict individual-dataset RMSE and record/tail/temporal guards as component_audit; also verify standalone, calibration and invalid-input contracts.',
                      chi_square_source='https://itl.nist.gov/div898/handbook/eda/section3/eda3674.htm',
                      assumptions='99% NIS uses nominal Gaussian diagonal/isotropic noise. Motion norm test treats current/reference normalized norm covariance as two independent equal isotropic terms. Qualification uses max(learned noise, startup prior, floor), retaining a fixed sensor-defined envelope. These are model assumptions, not guaranteed empirical false-alarm rates.')
        manifest_path.write_text(json.dumps(manifest,indent=2))
    manifest=json.loads(manifest_path.read_text())
    if hash_sources(baseline)!=manifest['baseline_sources']:
        raise ValueError('Frozen baseline sources changed')
    manifest['transforms']=REMOVED
    if a.combine:manifest['selected_transforms']=a.combine
    (out/'bin').mkdir(exist_ok=True);(out/'configs').mkdir(exist_ok=True)
    entries=load_cache(a.cache.resolve())
    for e in entries:e['baseline_file']=out/'baseline_predictions'/e['dataset']/(e['name']+'.npz')
    rows=[];table=out/'metrics_per_recording.csv'
    if table.exists():
        import csv
        with table.open() as f:
            for r in csv.DictReader(f):
                for k,v in list(r.items()):
                    if k in ['dataset','recording','category','variant']:continue
                    r[k]=v=='True' if v in ['True','False'] else float(v)
                rows.append(r)
    variants={'Baseline':[],**({k:[k] for k in TRANSFORMS if not a.only or k in a.only} if not a.combine else {'Combined':a.combine})}
    if a.production:variants={'Final':[]}
    for name,transforms in variants.items():
        if sum(r['variant']==name for r in rows)==149 and name!='Final':continue
        if name=='Final':rows=[r for r in rows if r['variant']!='Final']
        src=baseline if name=='Baseline' else out/'source'/name
        config=out/'baseline.conf' if name=='Baseline' else out/'configs'/(name+'.conf')
        if name!='Baseline':
            if src.exists():shutil.rmtree(src)
            snapshot(ROOT if name=='Final' else baseline,src)
            for transform in transforms:TRANSFORMS[transform](src)
            if name=='Final':config.write_bytes((ROOT/'config/config.conf').read_bytes())
            else:config.write_text(migrated((out/'baseline.conf').read_text(),[k for t in transforms for k in REMOVED[t]]))
        lib=compile_variant(src,out/'bin'/(name+'.so'),{})
        def run(e):
            q,t=run_variant(lib,config,e);control=None
            if name=='Baseline':
                e['baseline_file'].parent.mkdir(parents=True,exist_ok=True)
                np.savez_compressed(e['baseline_file'],q=q,rest=t[:,3].astype(bool),disturbed=t[:,7].astype(bool))
            else:
                with np.load(e['baseline_file']) as f:control={k:f[k].copy() for k in f.files}
            return dict(variant=name,**score(e,q,t,control))
        with ThreadPoolExecutor(max_workers=a.jobs) as pool:rows.extend(pool.map(run,entries))
        write_table(table,rows);summary=aggregate(rows);write_table(out/'summary.csv',summary);write_table(out/'decisions.csv',assess(rows,summary))
        print(name,[(r['dataset'],round(r['total_rmse_deg'],6),r['exact_recordings']) for r in summary if r['variant']==name],flush=True)
        manifest.setdefault('candidate_sources',{})[name]=hash_sources(src)
        manifest.setdefault('candidate_configs',{})[name]=hashlib.sha256(config.read_bytes()).hexdigest()
        manifest_path.write_text(json.dumps(manifest,indent=2))
    print('COMPLETE',out,flush=True)

if __name__=='__main__':main()
