"""RepoIMU synchronized optical orientation, SI sensors, native timestamps."""
from pathlib import Path
from scipy.spatial.transform import Rotation, Slerp
import numpy as np

def recordings(root):
    return sorted(Path(root).glob('**/*.csv'))

def load(path):
    x = np.genfromtxt(path, delimiter=';', skip_header=2)[:, :14]
    original_samples = len(x)
    if np.any(np.diff(x[:,0])<0): raise ValueError('Decreasing RepoIMU timestamps')
    # Rounded duplicate timestamps have no observable time separation: keep the last row.
    x = x[np.r_[np.diff(x[:,0])>0,True]]
    t = x[:, 0]-x[0, 0]
    valid = np.isfinite(x[:, 1:5]).all(axis=1)&(np.linalg.norm(x[:, 1:5],axis=1)>1e-8)
    if not valid.any(): raise ValueError('No optical ground truth: no finite nonzero reference quaternion')
    quality=dict(native_ground_truth_valid_samples=int(valid.sum()),
                 native_ground_truth_invalid_samples=int((~valid).sum()),
                 ground_truth_policy='Finite nonzero optical quaternions only; missing samples never imputed for scoring')
    x[~valid,1:5]=np.nan
    step = float(np.median(np.diff(t)))
    if np.allclose(np.diff(t),step,rtol=.02,atol=1e-6):
        return dict(time=t, ref=x[:, 1:5], acc=x[:, 5:8]/9.81,
                    gyro=x[:, 8:11], mag=x[:, 11:14],
                    meta=dict(**quality, reference_kind='Vicon relative orientation', timing='Native synchronized timestamps'))
    # Common uniform replay for BOTH models. Causal sample-and-hold sensors;
    # SLERP only the scoring reference, with no interpolation across long gaps.
    grid = np.arange(0,t[-1]+1e-9,step)
    grid = np.minimum(grid,t[-1])
    left = np.clip(np.searchsorted(t,grid,side='right')-1,0,len(t)-1)
    right = np.minimum(left+1,len(t)-1)
    ref = np.full((len(grid),4),np.nan)
    supported = valid[left]&valid[right]&((t[right]-t[left])<=3*step)
    quat = x[:,1:5].copy();quat[~valid]=[1,0,0,0]
    ref[supported] = Slerp(t,Rotation.from_quat(quat[:,[1,2,3,0]]))(grid[supported]).as_quat()[:,[3,0,1,2]]
    return dict(time=grid, ref=ref, acc=x[left,5:8]/9.81,
                gyro=x[left,8:11],mag=x[left,11:14],
                meta=dict(**quality, reference_kind='Vicon relative orientation',
                          source_samples=original_samples, duplicate_timestamps_removed=original_samples-len(x), native_dt_min_s=float(np.diff(t).min()),
                          native_dt_max_s=float(np.diff(t).max()), replay_step_s=step,
                          timing='Uniform median-dt grid; causal sensor hold shared by both models; reference SLERP; gaps >3dt excluded'))


def mount_reference(data, calibration_seconds=30.):
    """Register optical local axes to native IMU axes on the prefix only.

    A left world-frame correction alone cannot replace this right/body-frame
    mounting transform. Use shared optical/gyro kinematics; never estimator errors.
    """
    from app_oxiod.dataset import mount_reference as register_optical
    reference, meta=register_optical(data, calibration_seconds)
    meta['alignment_method']='RepoIMU prefix optical/gyro mounting + validated constant time offset'
    meta['reference_quality']='RepoIMU Vicon; body mounting/time fitted on prefix only; no evaluation fitting'
    return reference, meta
