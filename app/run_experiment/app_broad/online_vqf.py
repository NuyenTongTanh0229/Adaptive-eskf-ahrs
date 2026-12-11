"""Build and run the local causal VQF implementation with fresh state per trial."""
import ctypes
import shutil
import subprocess
import numpy as np


class OnlineVqf:
    def __init__(self, repo, output, dof):
        self.dof = dof
        source = output/'source/vqf'
        source.mkdir(parents=True)
        for name in ('vqf.cpp', 'vqf.hpp'):
            shutil.copy2(repo/'vqf/vqf/cpp'/name, source/name)
        shutil.copy2(repo/'vqf/LICENSES/MIT.txt', source/'LICENSE')
        shutil.copy2(repo/'app/run_experiment/common/vqf_online.cpp', source/'vqf_online.cpp')
        library = output/'vqf_online.so'
        subprocess.run(['g++', '-std=c++11', '-O3', '-shared', '-fPIC', '-I'+str(source),
                        str(source/'vqf_online.cpp'), str(source/'vqf.cpp'), '-o', str(library)], check=True)
        self.library = ctypes.CDLL(str(library.resolve()))
        array = np.ctypeslib.ndpointer(dtype=np.float64, flags='C_CONTIGUOUS')
        boolean = np.ctypeslib.ndpointer(dtype=np.bool_, flags='C_CONTIGUOUS')
        self.library.run_vqf_mode.argtypes = [ctypes.c_int, ctypes.c_double, ctypes.c_double,
            ctypes.c_ulong]+[array]*3+[boolean]+[array]*3+[boolean]*2
        self.library.run_vqf_mode.restype = None

    def run(self, gyro, accel, mag, dt, path):
        gyro, accel, mag = [np.ascontiguousarray(a, dtype=np.float64) for a in (gyro, accel, mag)]
        n = len(accel)
        q, bias, sigma = np.empty((n, 4)), np.empty((n, 3)), np.empty(n)
        rest, disturbed, fresh = np.empty(n, dtype=bool), np.empty(n, dtype=bool), np.ones(n, dtype=bool)
        self.library.run_vqf_mode(self.dof, dt, dt, n, gyro, accel, mag, fresh, q, bias, sigma, rest, disturbed)
        if not all(np.isfinite(a).all() for a in (q, bias, sigma)):
            raise ValueError('nonfinite VQF output')
        if np.max(np.abs(np.linalg.norm(q, axis=1)-1))>1e-5:
            raise ValueError('invalid VQF quaternion norm')
        np.savetxt(path, np.column_stack((np.arange(n)*dt, q, bias, sigma, rest, disturbed)),
                   delimiter=',', fmt='%.12g', comments='',
                   header='time_s,qw,qx,qy,qz,bias_x,bias_y,bias_z,bias_sigma,rest_detected,mag_dist_detected')
        return q
