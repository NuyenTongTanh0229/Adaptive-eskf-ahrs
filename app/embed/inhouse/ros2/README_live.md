# Inhouse: Proposed + VQF realtime

Run from the repository root, on the desktop with ROS 2 Humble:

```bash
./app/embed/inhouse/ros2/run_live_compare.sh
# Optional different serial port:
./app/embed/inhouse/ros2/run_live_compare.sh /dev/ttyACM0
```

The script builds current repository code, reads `config/config.conf`, starts
`fusion_compare_node` and opens `inhouse_live.xml` in PlotJuggler. In its ROS2
topic selection dialog, keep the selected topics and press OK. If asked to start
the saved streaming plugin, choose Yes. Close PlotJuggler or press Ctrl+C in the
launching terminal to stop both processes. Do not run the old `imu_node` against
the same USB port simultaneously. Configuration changes require a restart.

Both algorithms run on the **host**, using identical raw samples and ENU/9D.
Proposed uses the current portable C filter; VQF uses the bundled official C++
implementation and its default parameters. Existing firmware is not flashed.
The reader processes every complete received frame, including multiple frames
in one read. Publication is limited to 100 Hz; fusion runs at the received rate.
Keep the board still during startup and bias initialization.

| Topic | Contents |
|---|---|
| `/imu/proposed`, `/imu/vqf` | Quaternion, raw gyro rad/s, acceleration m/s² |
| `/imu/{proposed,vqf}/rpy_deg` | Vector x=roll, y=pitch, z=yaw, degrees |
| `/imu/{proposed,vqf}/bias_deg_s` | Estimated gyro bias, degrees/s |
| `/imu/data_raw`, `/imu/mag` | Raw SI measurements; magnetic field in tesla |
| `/imu/mcu`, `/imu/mcu/rpy_deg` | Quaternion already sent by installed firmware |
| `/imu/proposed/status` | x=rest, y=heading update used, z=bias initialized |
| `/imu/vqf/status` | x=rest, y=magnetic disturbance, z=changed magnetic sample |
| `/imu/comparison/stream_stats` | x=received Hz, y=magnetic changes Hz, z=model Hz |
| `/imu/comparison/angular_difference_deg` | SO(3) angle between the two estimates |

The layout has RPY and gyro bias tabs, each with Proposed/VQF overlays.
Header timestamps are shared between models. Euler yaw wraps at ±180 degrees;
this can produce vertical lines without a discontinuity in the quaternion.
The angular difference is **not ground truth error**. Firmware version and MCU
quaternion frame are not verified, so MCU orientation is a diagnostic topic.

## Timing limitations of the installed legacy protocol

The 52-byte packet has no device timestamp, sequence counter or magnetic freshness
flag. By default, the bridge estimates a fixed received sample interval during
the first three seconds (observed approximately 475–476 Hz on this device).
That cannot recover samples skipped inside firmware/USB. Set `sample_rate_hz`
only if the received stream's actual cadence is independently known.
Both filters use the same estimated interval. A receive gap over one second
resets both filters; an opened but disconnected USB port requires restarting.

Magnetic freshness is inferred from changed raw XYZ counts (observed about
10.2 changes/s), with its interval estimated at startup. Identical successive
magnetic conversions are indistinguishable from stale values. True device
timestamps, a sequence counter and freshness flag need a firmware protocol
extension for a more rigorous realtime comparison.

## Verification

```bash
source /opt/ros/humble/setup.bash
ROS_DOMAIN_ID=71 /usr/bin/python3 app/embed/inhouse/tests/live_compare_smoke.py \
  build/ros2_live_install/imu_data_ros2/lib/imu_data_ros2/fusion_compare_node
ROS_DOMAIN_ID=71 /usr/bin/python3 app/embed/inhouse/tests/ros_bridge_smoke.py \
  build/ros2_live_install/imu_data_ros2/lib/imu_data_ros2/imu_node
```

Tests use a pseudo-terminal in a separate ROS domain. They check fragmented and
batched packets, both unit quaternion outputs, stationary tilt, shared timestamps,
SI units, and compatibility with the original bridge.
