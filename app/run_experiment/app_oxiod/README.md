# Oxford Inertial Odometry comparison

Run Oxford and save raw estimator outputs, error tables and flat Matplotlib PNG charts:

```bash
python3 -B app/run.py --dataset oxiod --output Results_new --jobs 2
```

Use `--dataset oxiod` for Oxford only, `--select <source-path-substring>` to
select recordings, or `--limit 1` for a small smoke run. Use `--from-run <cache>` to export a completed replay again without rerunning filters.

`dataset.py` converts the iOS and Android schemas documented by the local data.
Only synchronized IMU recordings paired with Vicon `vi*.csv` or `hand*.csv` are included.
The bundled dataset contains 132 such recordings. Tango/large-scale recordings
and recordings without a Vicon pair are excluded. Vicon pairs use aligned
rows at 100 Hz because exported epoch timestamps have lost precision. The
provided XLSX durations corroborate this rate.

Both filters start fresh and receive the same IMU values and fresh magnetic
sample events. No reference data is passed to an estimator. Postprocessing fits
one fixed marker-to-IMU mount and constant pose/gyro time offset from the first
30 seconds. Search is bounded to +/-0.5 s; accept an offset only if gyro residual
falls by at least 20% in both fit blocks and held-out prefix blocks (and validation
improvement exceeds 0.005 rad/s). Otherwise retain zero offset. Quaternion Slerp
shifts the reference, excluding unsupported boundaries/gaps. Positive offset means
reference(t) = pose(t-offset). One constant yaw offset per estimator then uses
seconds 25-30, restricted so its source poses also remain inside the prefix. Scoring uses
only later valid samples. This protocol measures prefix-aligned orientation
tracking, not absolute magnetic heading. Per-record calibration residuals are
retained so mounting/reference quality is visible.

The reference is transformed as `R_world_imu(t) = R_world_marker(t-offset) * R_marker_imu`.
The mount and accepted time offset are shared by ERF and VQF. A rejected time
shift retains zero; the best candidate and validation residuals remain visible.
`csv_results/reference_alignment.csv` lists the fitted mount quaternion (xyzw),
accepted/candidate time offsets, gyro residuals and heading offsets for every
recording. Per-record `metadata.json` retains the complete fit metadata.
A recording that cannot be registered is retained as unscored, never compared
against an unregistered marker pose. Exporting a legacy cache also excludes Tango
and requires registered Vicon scores.
