#!/usr/bin/env python3
"""Run only this dataset with its own adapter and reports."""
import runpy
import sys
from pathlib import Path
folder=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(folder))
sys.argv[1:1]=['--dataset', 'repoimu']
runpy.run_path(str(folder/'run.py'),run_name='__main__')
