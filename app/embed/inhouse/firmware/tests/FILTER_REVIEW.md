# Filter review — 2026-10-09

Scope: current source, not confirmation of the firmware flashed on the board.
No estimator parameters or firmware behavior changed during this review.

## Verified numerical behavior

`sh tests/run_filter_tests.sh`: all existing host checks pass. Coverage includes
quaternion radians, observation Jacobians, bias convergence, covariance symmetry,
stationary tilt correction, held magnetometer samples and translation fixtures.
`make -j4`: nothing to rebuild; this is not a fresh firmware build or flash.

Additional reproducible probe:

The old standalone filter probe has been retired. Run the shared portable-core
checks through `sh tests/run_filter_tests.sh` instead.


All cases run 30 seconds at 1 kHz, with raw gyro Z=0.02 rad/s and
100 Hz mag when available. These are diagnostic examples, not hardware accuracy
measurements. Existing host CMSIS substitutes do not verify MCU execution timing.

| Case | Pitch rad | Bias Z rad/s | Startup bias complete | Rest detected |
|---|---:|---:|---|---|
| Ideal calibrated input | 0 | 0.02000 | yes | yes |
| Accel X offset +0.16 g | -0.1587 | 0.02000 | yes | yes |
| Mag direction alternates +/-0.5 deg | 0 | 0.01994 | no | no |
| No magnetometer | 0 | 0.01999 | no | yes |

The missing-mag case is stationary by construction. Its bias success does not
prove the detector can distinguish slow constant yaw rotation from gyro bias.
The noisy-mag case still estimates bias through heading updates; failure of rest
detection does not, by itself, prove yaw will drift.

## Findings

1. **Calibration absent at the EKF input.** `main_app.c` scales raw accel/gyro
   and supplies raw mag directly. No offset/scale or mounting matrix is applied
   before `filter_step`. Accel normalization does not remove offset. The filter
   has gyro-bias states, but no accel-bias states. The offset probe reproduces
   an incorrect stationary tilt. ROS YAML bias values affect published vectors,
   not the firmware quaternion.

2. **Mag direction stability gates are tight and use raw direction.**
   `initialize_gyro_bias` and adaptive rest detection compare squared unit-vector
   displacement against 0.000025 (roughly 0.29 deg between directions). Startup
   also requires accel norm within 0.03 g and fresh mag within 0.1 s for two
   uninterrupted seconds. Real noise can keep restarting those windows, preventing
   the rest bias observation and rest-only noise learning. Use measured mag noise
   to design filtered stability checks; blindly widening the gate risks learning
   slow rotation as bias.

3. **No-mag rest detection cannot establish stationary yaw.** When there is no
   valid/fresh magnetic direction, `direction_stable` defaults to true. Constant
   slow yaw below the gyro threshold can be indistinguishable from gyro offset.
   This limitation needs explicit treatment for the advertised 6D fallback.

4. **Stationary tilt correction can be disabled by the movement gate.**
   `compensate` requires accepted mag and either norm deviation >0.08 g or
   estimated linear acceleration >0.08 g outside detected rest. In this branch,
   accel observation rows are zeroed. Bad calibration plus failed rest detection
   could therefore remove tilt correction. This conditional path is verified in
   source; occurrence on hardware has not been measured.

5. **Reference axes must be aligned before CV7 comparison.** Default `a_ref` is
   +Z and the horizontal `m_ref` points +X. This places magnetic north along world
   +X, whereas the CV7 config requests ENU. An explicit orientation conversion
   and physical mounting alignment are needed. ROS `convert_coordinate` currently
   flips vector Y/Z only, without converting orientation. The USB quaternion is
   w,x,y,z and the ROS field assignment preserves this ordering correctly.

6. **USB transmit buffer lifetime risk.** The application passes `&imu_raw` to
   asynchronous CDC transmission and overwrites the same structure on the next
   iteration before checking transfer completion. `CDC_Transmit_HS` checks busy
   only after the overwrite; its return is ignored. A transfer that remains busy
   can lose frames or observe modified packet data. The packet also lacks a CRC
   and sequence number. This is a data-integrity risk, not a demonstrated cause
   of smooth stationary drift. Use a stable transmit buffer until completion.

7. **Secondary EKF modeling limitations.** After injecting quaternion error,
   covariance is Joseph-updated but not transformed by the error-state reset
   Jacobian. Normalized accel observations also reuse raw component variances
   rather than their transformed covariance. These approximations merit tests
   for large corrections and calibration errors; they have not been established
   as the cause of the observed 0.16 rad offset.

## Checks that did not reveal an obvious mismatch

Quaternion propagation uses `sinf/cosf` in radians. Gravity observations use
`C^T*a_ref` and match the tested right-error Jacobian. Sensor configuration and
conversion constants both select +/-16 g and +/-1000 deg/s in source. TIM1 at
the current HSI 64 MHz clock and configured dividers gives a nominal 4 kHz tick;
dt uses elapsed ticks rather than the intended fixed sampling frequency.
Actual interval jitter, sensor data freshness, SPI failures and execution cost
still require measurement on the board.

## Next hardware evidence

Log at a modest rate: input accel in g, raw gyro in rad/s, bias, fresh-mag flag,
gyro_bias_initialized, rest_detected, mag_weight, mag_disturbed, compensation
active, actual dt and quaternion. Compare tilt from pre-EKF accel to quaternion
tilt in the same axes. Collect six-face accel data and rotating mag data before
choosing calibration coefficients. Do not copy ROS YAML offsets into firmware
without confirming sensor identity, units and calibration conditions.
