# IMU Inhouse + fusion + ROS 2

Pipeline: BMI270/LIS2MDL → read_sample → fusion_task → publish → USB CDC
→ imu_data_ros2/imu_node → imu/data_thingy, imu/mag.

```text
app/embed/inhouse/
  main_app.c       Board app: sensor callbacks → fusion → USB
  firmware/        STM32 project, drivers, HAL, USB, Makefile, linker/startup
  ros2/            ROS 2 workspace and comparison tools
    imu_data_ros2/ ROS package: serial reader, node, config, launch
  pc_decode/       Existing standalone PC decoding tools
  tests/           Serial → ROS integration test
```

All board-specific dependencies are local to this directory. The portable
filter remains shared in root `src/`, and the callback wrapper in `app/embed/`.
The Makefile builds `app/embed/inhouse/main_app.c` and root `src/`.
The obsolete board-local filter/application copies have been removed.

`main_app.c` implements the board entry point. The firmware Makefile selects it
and links the portable filter sources from `src/` at the repository root. Build from the repository root:

```sh
make -C app/embed/inhouse/firmware -j4
```

The output is app/embed/inhouse/firmware/build/imu_inhouse.{elf,hex,bin}.
Flash with your existing board procedure. STM32CubeIDE projects need the same
source/include changes as the Makefile; their project files are not updated.

TIM1 ticks at 4 kHz; each successful scheduled read advances the filter with
measured elapsed time, nominally 1 kHz. Sensor units and axes match the original
firmware. Apply board calibration/axis mapping in read_sample when needed.
Configuration is set in C with options_default; host fusion.conf is not loaded.
Keep the board still during gyro bias startup.

The existing little-endian packet is preserved: 0x5AA5, 3 int16 accel,
3 int16 gyro, 3 int16 mag, 4 float64 quaternion (w,x,y,z), packed, 52 bytes.
The USB layer copies accepted packets into its own buffer. Busy packets are
skipped without delaying fusion. Raw accel/gyro remain raw measurements in this
protocol; the quaternion comes from fusion. Filter bias and linear acceleration
are available locally but are not transmitted in this packet.

## ROS 2 Humble

Use the existing ROS package, with updated serial parameters and SI conversion:

```sh
source /opt/ros/humble/setup.bash
cd app/embed/inhouse/ros2
colcon build --packages-select imu_data_ros2
source install/setup.bash
ros2 launch imu_data_ros2 imu_ros2.launch.py
```

Edit imu_data_ros2/config/imu_config.yaml before building, or run directly:

```sh
ros2 run imu_data_ros2 imu_node --ros-args -p port:=/dev/ttyACM0 -p baudrate:=460800
ros2 topic echo /imu/data_thingy
ros2 topic echo /imu/mag
```

The bridge publishes acceleration in m/s² (including gravity), gyro in rad/s,
and LIS2MDL magnetic field in tesla (1.5 mGauss/LSB = 1.5e-7 T/LSB).
Default host biases are zero; enter measured calibration if required. Host
bias parameters affect published vectors, not the MCU quaternion. Optional
convert_coordinate rotates the body axes 180 degrees about X, consistently
for quaternion, accel, gyro and mag; leave false for original board axes.

Frame ID is imu_link. ROS timestamps are host reception times. Covariance is
unknown (zero). The legacy protocol has no checksum, device timestamp or mag
freshness flag: repeated mag values are republished, and the reader retains only
the latest complete frame per read. It is not a lossless 1 kHz recording link.
ROS is a host bridge, not micro-ROS on the MCU.

Before deployment, verify axis orientation, stationary gravity/quaternion,
USB reconnect behavior, and processing time against the 1 ms budget on hardware.

## Validation without a board

Build the ROS node, then run the pseudo-terminal integration test:

```sh
source /opt/ros/humble/setup.bash
export ROS_LOG_DIR=/tmp/erf-ros-logs
/usr/bin/python3 app/embed/inhouse/tests/ros_bridge_smoke.py /path/to/imu_node
```

It checks serial port parameter handling, fragmented packets, topic delivery,
SI conversion and the optional body rotation. Hardware timing and USB transport
still require the board. The root CMake test targets currently reference a
missing `test/` directory; use `-DBUILD_TESTING=OFF` for a host build until those
sources are restored.
