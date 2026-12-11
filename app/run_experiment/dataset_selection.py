"""Explicit recording subsets described in the VQF manuscript, section 3.1."""
from pathlib import Path

PAPER_COUNTS={'broad':39,'oxiod':71,'repoimu':21,'sassari':18}
OXIOD_CATEGORIES={'handbag','handheld','pocket','running','slow walking','trolley'}


def paper_exclusion(dataset,entry):
    if dataset=='repoimu':
        path=Path(entry)
        if path.parent.name!='TStick':return 'Paper uses T-Stick only; Pendulum excluded'
        if 'Static' in path.stem:return 'No optical ground truth in static recording'
        if path.stem.startswith('TStick_Test05_'):return 'Paper excludes all Test05 trials due to artifacts'
        if path.stem=='TStick_Test06_Trial1':return 'Paper excludes Test06 Trial1 due to artifacts'
        if path.stem.startswith('TStick_Test10_'):return 'Paper excludes all Test10 trials due to artifacts'
    elif dataset=='oxiod':
        # The category is the parent immediately above data*/syn or the top-level folder.
        if not any(part in OXIOD_CATEGORIES for part in Path(entry).parts):
            return 'Outside the six OxIOD categories selected in the paper'
    return None


def select(selections,profile):
    if profile=='all':return selections,[]
    if profile!='vqf-paper':raise ValueError('Unknown selection profile: '+profile)
    selected={};excluded=[]
    for dataset,entries in selections.items():
        selected[dataset]=[]
        for entry in entries:
            reason=paper_exclusion(dataset,entry)
            if reason:excluded.append(dict(dataset=dataset,recording=str(entry),reason=reason))
            else:selected[dataset].append(entry)
        if len(selected[dataset])!=PAPER_COUNTS[dataset]:
            raise ValueError(f'Paper subset {dataset}: expected {PAPER_COUNTS[dataset]} recordings, found {len(selected[dataset])}')
    return selected,excluded
