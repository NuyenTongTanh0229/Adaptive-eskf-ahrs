#!/usr/bin/env python3
"""Export a previously verified NPZ run to error/compare/result/errors.log without rerunning filters."""
import argparse
import csv
import json
from pathlib import Path
import shutil
import numpy as np
from run import write_csv
from results import save_recording,finish_report


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--from-run',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();source=args.from_run.resolve();out=args.output.resolve()
    if out.exists():parser.error('Choose a new output directory')
    caches=sorted(source.glob('*/*/predictions.npz'))
    if not caches:parser.error('No legacy prediction archives in source')
    out.mkdir(parents=True)
    for filename in ['config.conf','paper_selection.json','selection_exclusions.json','dataset_inventory.json']:
        if (source/filename).is_file():shutil.copy2(source/filename,out/filename)
    manifest=json.loads((source/'manifest.json').read_text())
    manifest.update(exported_from=str(source),layout='error/compare/result/errors.log',filter_replay=False)
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2))
    old={(r['dataset'],r['recording'],r['model']):r for r in csv.DictReader((source/'metrics_per_recording.csv').open())}
    rows=[]
    for p in caches:
        dataset=p.parent.parent.name;name=p.parent.name;metadata=json.loads((p.parent/'metadata.json').read_text())
        print(dataset,name,flush=True)
        with np.load(p) as data:
            new=save_recording(out,dataset,name,data['time_s'],data['ground_truth'],
                     {'Proposed':data['proposed'],'VQF':data['vqf']},data['evaluation_mask'],metadata['calibration_seconds'],metadata)
        for r in new:
            previous=old[(dataset,name,r['model'])]
            if r['n']!=int(previous['n']) or not np.isclose(r['total_rmse_deg'],float(previous['total_rmse_deg']),atol=1e-8):
                raise ValueError('Score changed during export: '+name)
        rows.extend(new);write_csv(out/'metrics_per_recording.csv',rows)
    failures=json.loads((source/'failures.json').read_text());exclusions=json.loads((source/'exclusions.json').read_text())
    for filename,value in [('failures.json',failures),('exclusions.json',exclusions)]:
        (out/filename).write_text(json.dumps(value,indent=2))
    finish_report(out,rows,manifest,failures,exclusions)
    (out/'validation.json').write_text(json.dumps(dict(recordings_exported=len(caches),
        original_quaternion_scores_preserved=True,full_resolution_csv=True,
        layout='error/compare/result/errors.log',source=str(source)),indent=2))
    print('Exported',len(caches),'recordings to',out,flush=True)

if __name__=='__main__':main()
