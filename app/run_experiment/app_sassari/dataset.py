"""Sassari v5: all three speeds and all six physical sensor units."""
from pathlib import Path
import numpy as np
from scipy.io import loadmat
SENSORS = ('XS1', 'XS2', 'AP1', 'AP2', 'SH1', 'SH2')

def recordings(root):
    return [(p, s) for p in sorted(Path(root).glob('*_v5.mat')) for s in SENSORS]

def load(path, sensor):
    d = loadmat(path); x = d[sensor]
    return dict(time=np.arange(len(x))/100., acc=x[:, 1:4]/9.81,
                gyro=x[:, 4:7], mag=x[:, 7:10], ref=d['Qs'],
                meta=dict(reference_kind='Vicon eight-marker SVD Qs', sensor=sensor,
                          timing='Synchronized 100 Hz; packet counters are not seconds',
                          registration='Documented coincident board/sensor axes; constant world frame fitted on prefix'))
