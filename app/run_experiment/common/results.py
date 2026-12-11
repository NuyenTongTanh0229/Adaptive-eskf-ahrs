"""Dataset reports: error/, compare/, result/ and one errors.log per dataset."""
import csv
import json
import os
from pathlib import Path
import warnings
os.environ.setdefault('MPLCONFIGDIR','/tmp/erf-matplotlib')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation
from comparison_metrics import errors

AXES=('roll','pitch','yaw')


def write_table(path,rows):
    if not rows:return
    with Path(path).open('w',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)


def euler(q):
    result=np.full((len(q),3),np.nan)
    valid=np.isfinite(q).all(axis=1)&(np.linalg.norm(q,axis=1)>1e-8)
    with warnings.catch_warnings():
        warnings.simplefilter('ignore',UserWarning)
        result[valid]=Rotation.from_quat(q[valid][:,[1,2,3,0]]).as_euler('xyz',degrees=True)
    return result


def euler_error(estimate,reference):
    return (estimate-reference+180.)%360.-180.


def barplot(path,values):
    count=len(values);width=.8/max(count,1)
    fig,ax=plt.subplots(figsize=(12,max(4.5,2+count*.6)));y=np.arange(4)
    for i,(label,value) in enumerate(values.items()):
        bars=ax.barh(y+(i-(count-1)/2)*width,value,height=width*.9,label=label)
        ax.bar_label(bars,fmt='%.3f',padding=3)
    ax.set_yticks(y,['Roll','Pitch','Yaw','Total SO(3)']);ax.set_xlabel('RMSE (deg)')
    ax.legend();ax.grid(axis='x',alpha=.2);ax.margins(x=.22)
    fig.tight_layout();fig.savefig(path,dpi=140);plt.close(fig)


def save_recording(out,dataset,name,time,reference,predictions,mask,prefix,metadata):
    out=Path(out);folder=out/dataset
    for child in ['error','compare','result']:(folder/child).mkdir(parents=True,exist_ok=True)
    angles={'gt':euler(reference)}
    angles.update({model.lower():euler(q) for model,q in predictions.items()})
    mask=np.asarray(mask,dtype=bool)
    valid=np.isfinite(angles['gt']).all(axis=1)
    if not mask.any() or np.any(mask&~valid):raise ValueError('Invalid reference in evaluation mask')
    rows=[];bars={}
    for model,q in predictions.items():
        key=model.lower()
        if not np.isfinite(q).all() or np.any(np.linalg.norm(q,axis=1)<1e-8):raise ValueError('Invalid prediction')
        quaternion_errors=errors(q[mask],reference[mask]);rmse=np.sqrt(np.mean(quaternion_errors**2,axis=0))
        component=euler_error(angles[key][mask],angles['gt'][mask]);rpy=np.sqrt(np.mean(component**2,axis=0))
        row=dict(dataset=dataset,recording=name,model=model,n=int(mask.sum()),
                 total_rmse_deg=float(rmse[0]),heading_rmse_deg=float(rmse[1]),tilt_rmse_deg=float(rmse[2]),
                 total_mae_deg=float(quaternion_errors[:,0].mean()),total_p95_deg=float(np.percentile(quaternion_errors[:,0],95)),
                 total_max_deg=float(quaternion_errors[:,0].max()),
                 **{axis+'_rmse_deg':float(rpy[i]) for i,axis in enumerate(AXES)})
        rows.append(row);bars[model]=[*rpy,rmse[0]]
    # One full-resolution CSV per recording, with reference, both estimators, and masks.
    header=['time_s','ground_truth_valid','evaluation_valid'];columns=[time,valid.astype(int),mask.astype(int)]
    for label,q in [('gt',reference),*[(k.lower(),v) for k,v in predictions.items()]]:
        header.extend([label+'_'+c for c in ['qw','qx','qy','qz','roll_deg','pitch_deg','yaw_deg']])
        columns.extend([q,angles[label]])
    csv_path=folder/'result'/(name+'.csv')
    temporary=csv_path.with_suffix('.csv.tmp')
    np.savetxt(temporary,np.column_stack(columns),delimiter=',',comments='',header=','.join(header),
               fmt=['%.12g','%d','%d']+['%.12g']*(len(header)-3))
    temporary.replace(csv_path)
    # Include invalid references as NaN so plots do not falsely join missing intervals.
    step=max(1,len(time)//4000);index=np.arange(0,len(time),step)
    fig,axes=plt.subplots(3,1,figsize=(13,8),sharex=True)
    for i,ax in enumerate(axes):
        for key,label in [('gt','Ground truth'),*[(k.lower(),k) for k in predictions]]:
            ax.plot(time[index],angles[key][index,i],label=label,lw=1,alpha=.85)
        if prefix:ax.axvspan(0,prefix,color='gray',alpha=.15)
        ax.set_ylabel(AXES[i].capitalize()+' (deg)');ax.grid(alpha=.2)
    axes[0].legend();axes[-1].set_xlabel('Time (s)');fig.suptitle(name)
    fig.tight_layout();fig.savefig(folder/'compare'/(name+'.png'),dpi=140);plt.close(fig)
    barplot(folder/'error'/(name+'.png'),bars)
    meta_path=out/'recordings.json'
    meta=json.loads(meta_path.read_text()) if meta_path.exists() else {}
    meta[dataset+'/'+name]=metadata
    meta_path.write_text(json.dumps(meta,indent=2))
    return rows


def finish_report(out,rows,manifest,failures,exclusions):
    out=Path(out);aggregate=[]
    metric_keys=['total_rmse_deg','heading_rmse_deg','tilt_rmse_deg',*[a+'_rmse_deg' for a in AXES]]
    for dataset in dict.fromkeys(r['dataset'] for r in rows):
        dataset_rows=[r for r in rows if r['dataset']==dataset];totals={}
        for model in dict.fromkeys(r['model'] for r in dataset_rows):
            group=[r for r in dataset_rows if r['model']==model]
            if not group:continue
            n=sum(int(r['n']) for r in group)
            values={k:float(np.sqrt(sum(int(r['n'])*float(r[k])**2 for r in group)/n)) for k in metric_keys}
            aggregate.append(dict(dataset=dataset,model=model,recordings=len(group),n=n,**values))
            totals[model]=[values[a+'_rmse_deg'] for a in AXES]+[values['total_rmse_deg']]
        barplot(out/dataset/'error/summary.png',totals)
        with (out/dataset/'errors.log').open('w',newline='') as f:
            f.write('# Units: degrees. roll/pitch/yaw: wrapped Euler XYZ differences in [-180,180).\n')
            f.write('# RMSE uses evaluation_valid=1 only; calibration excluded; summary is sample-weighted.\n')
            f.write('# Euler component errors depend on convention and become singular near pitch +/-90 deg.\n')
            fields=['recording','model','n',*[a+'_rmse_deg' for a in AXES],'total_rmse_deg','heading_rmse_deg','tilt_rmse_deg']
            writer=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore');writer.writeheader();writer.writerows(dataset_rows)
            for row in [r for r in aggregate if r['dataset']==dataset]:writer.writerow(dict(row,recording='SUMMARY'))
    write_table(out/'summary.csv',aggregate)
    metadata_path=out/'recordings.json'
    quality=[]
    if metadata_path.exists():
        for name,metadata in json.loads(metadata_path.read_text()).items():
            reference=metadata.get('reference_quality_diagnostics')
            magnetic=metadata.get('magnetic_quality_diagnostics',{})
            if reference is not None:
                quality.append(dict(recording=name,flagged_adjacent_pairs=reference['flagged_adjacent_pairs'],
                    max_optical_jump_deg=reference['max_optical_jump_deg'],
                    mag_norm_min=magnetic.get('norm_min'),mag_norm_max=magnetic.get('norm_max'),
                    policy='Descriptive only; all original evaluation samples retained'))
    write_table(out/'quality.csv',quality)
    lines=['# Experiment results','',f"Proposed: {manifest['proposed']}. Selection: {manifest.get('selection','all')}. Config snapshot: config.conf.",'',
           '| Dataset | Model | Recordings | Total RMSE (deg) | Roll | Pitch | Yaw |',
           '|---|---|---:|---:|---:|---:|---:|']
    for row in aggregate:
        lines.append('| {dataset} | {model} | {recordings} | {total_rmse_deg:.3f} | {roll_rmse_deg:.3f} | {pitch_rmse_deg:.3f} | {yaw_rmse_deg:.3f} |'.format(**row))
    lines+=['', 'Each dataset has exactly:', '',
            '- `error/`: horizontal RMSE comparison charts per recording and `summary.png`.',
            '- `compare/`: only ground-truth / Proposed / VQF comparison images for selected recordings.',
            '- `result/`: one full-resolution estimation CSV per selected recording.',
            '- `errors.log`: per-recording and aggregate roll/pitch/yaw RMSE for both models.', '',
            'CSV columns: time_s, ground_truth_valid, evaluation_valid; gt/proposed/vqf quaternion wxyz and Euler XYZ roll/pitch/yaw in degrees. NaN reference rows are never scored.',
            'Euler errors are wrapped to [-180,180); total orientation error is quaternion SO(3), independent of Euler wrapping. Component RMSE is convention-dependent near gimbal lock.',
            'BROAD: absolute ENU. OxIOD: prefix mounting/time + heading registration. RepoIMU: prefix body mounting/time + world registration. Sassari: prefix world registration. Evaluation never fits a transform.',
            f'Replay failures: {len(failures)}. Missing-reference exclusions: {len(exclusions)}.',
            'Config, selection, source hashes and per-recording registration are retained at the run root in JSON files.',
            'quality.csv reports optical/gyro disagreements and magnetic ranges; diagnostics never remove evaluation samples.', '']
    if manifest.get('selection')=='vqf-paper':
        lines+=['Paper selection: 39 BROAD, 71 OxIOD, 21 RepoIMU T-Stick, 18 Sassari (149 recordings). TUM VI and EuRoC are absent locally. This follows recording selection only, not every published 6D/offline/TAGPx experiment.','']
    (out/'README.md').write_text('\n'.join(lines))
    return aggregate
