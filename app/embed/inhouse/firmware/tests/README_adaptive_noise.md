# Automatic EKF noise updates

References: 2203.17024v2.pdf (Laidig and Seel, VQF), Algorithms 2/3 and
Eqs. (8), (49)-(51), https://github.com/dlaidig/vqf/tree/main/vqf/cpp.
This is a six-state EKF extension inspired by VQF, not a full VQF port.

Every filter_step calls update_filter_noise before gravity estimation and
attitude prediction. Parameters are in filter.noise.params; time constants and
variance floors must remain positive. Gyro/accel variances learn only at rest;
mag variance additionally requires a clean field. Angle Q is sample gyro variance
times dt squared; bias Q/W_rest follow VQF-inspired covariance parametrization.
Rest uses gyro/accel low-pass deviations, bias-corrected gyro below 2 deg/s and
magnetic direction stability for 1.5 seconds. Bias is limited to 5 deg/s.

MCU startup gyro bias is averaged over two seconds of stable accel, gyro and
magnetic direction. A magnetic gap over 100 ms resets startup. Acceleration must
be near 1 g and raw gyro components within the 5 deg/s bias limit. The estimate
initializes bias/covariance and rest updates continue learning afterward.
Keep the sensor stationary in a stable magnetic field for at least two seconds.

The magnetic reference initializes from stable norm/dip independently of rest.
Only fresh samples advance reference/recovery timers and magnetic noise learning.
Dip uses the gyro-propagated ESKF gravity prior. References
track slow changes with tau=20 s. Clean recovery takes 0.5 s; disturbance rejection
lasts 60 s before weaker correction. A persistent new field requires rotation.
Accepted dip updates m_ref while preserving its horizontal north direction.

The portable ESKF uses raw acceleration filtered in a gyro-only frame as its
gravity observation; there is no separate acceleration compensation estimator.

Quaternion initializes tilt from the configured a_ref, supporting both +Z and
-Z conventions. Default is +Z. The magnetic reference vertical component uses
a_ref[2]*inclination. The gyro integrator uses radians and observation Jacobians
match the right quaternion error convention. Joseph updates preserve covariance
symmetry. ROS orientation copies the MCU quaternion; ROS bias correction applies
only to published gyro/accel and is not fed back to the MCU.

Run sh tests/run_filter_tests.sh for host numerical checks. Synthetic tests cover
rest/noise learning, magnetic rejection/recovery, gyro bias, quaternion conventions,
Jacobian finite differences, acceleration removal and held magnetic samples.
Synthetic results do not establish measured hardware accuracy or real-time cost.
