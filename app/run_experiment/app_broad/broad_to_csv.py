#!/usr/bin/env python3
"""Convert locally supplied BROAD MAT data to the canonical replay input.

Dependencies: numpy, scipy. Sensor axes and startup are unchanged. Optical
reference is exported separately, never used to initialize the filter.
BROAD attribution and units: see data/broad/README.md and each MAT info field.
"""
import argparse
import csv
from pathlib import Path

HEADER = 'time_s,dt_s,ax_g,ay_g,az_g,gx_rad_s,gy_rad_s,gz_rad_s,mx,my,mz,mag_fresh'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--reference-output', type=Path)
    parser.add_argument('--gravity', type=float, default=9.81,
                        help='m/s^2 per g; default matches firmware convention')
    args = parser.parse_args()
    import numpy as np
    from scipy.io import loadmat
    data = loadmat(args.input)
    rate = float(np.asarray(data['sampling_rate']).item())
    if not np.isfinite(rate) or rate <= 0:
        parser.error('invalid sampling_rate')
    if not np.isfinite(args.gravity) or args.gravity <= 0:
        parser.error('gravity must be finite and positive')
    acc, gyr, mag = [np.asarray(data[k], dtype=float) for k in ('imu_acc', 'imu_gyr', 'imu_mag')]
    n = len(acc)
    if n == 0 or any(a.shape != (n, 3) or not np.isfinite(a).all() for a in (acc, gyr, mag)):
        parser.error('expected nonempty finite Nx3 sensor arrays')
    ref = movement = None
    if args.reference_output:
        ref = np.asarray(data['opt_quat'], dtype=float)
        movement = np.asarray(data['movement']).reshape(-1)
        if ref.shape != (n, 4) or movement.shape != (n,):
            parser.error('reference length mismatch')
    dt = 1.0 / rate
    # Exclusive creation protects the dataset and existing outputs.
    with args.output.open('x', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(HEADER.split(','))
        for i in range(n):
            writer.writerow([i * dt, dt, *(acc[i] / args.gravity), *gyr[i], *mag[i], 1])
    if args.reference_output:
        with args.reference_output.open('x', newline='') as stream:
            writer = csv.writer(stream)
            writer.writerow(['time_s', 'qw', 'qx', 'qy', 'qz', 'movement'])
            for i in range(n):
                writer.writerow([i * dt, *ref[i], int(bool(movement[i]))])
    print(f'Converted {n} samples at {rate:g} Hz; accel / {args.gravity:g}, gyro rad/s, mag unchanged')


if __name__ == '__main__':
    main()
