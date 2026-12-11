#!/usr/bin/env bash
# Build the current source, run both estimators and open their saved plots.
set -eo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
repo_dir="$(cd "$script_dir/../../../.." && pwd)"
source /opt/ros/humble/setup.bash
cd "$repo_dir"
colcon --log-base /tmp/erf-ros-live-build-log build \
  --base-paths "$script_dir/imu_data_ros2" \
  --build-base build/ros2_live --install-base build/ros2_live_install \
  --packages-select imu_data_ros2 --cmake-args -DCMAKE_BUILD_TYPE=Release
source build/ros2_live_install/setup.bash
export ROS_LOG_DIR=/tmp/erf-ros-live-logs
port="${1:-/dev/serial/by-id/usb-STMicroelectronics_STM32_Virtual_ComPort_358B34753135-if00}"
if fuser "$port" >/dev/null 2>&1; then
  echo "USB is already open. Stop the running IMU reader before starting another." >&2
  exit 1
fi
node_pid= gui_pid=
cleanup() {
  [[ -z "$gui_pid" ]] || kill "$gui_pid" 2>/dev/null || true
  [[ -z "$node_pid" ]] || kill "$node_pid" 2>/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT TERM
ros2 run imu_data_ros2 fusion_compare_node --ros-args \
  -p "port:=$port" -p "config:=$repo_dir/config/config.conf" &
node_pid=$!
sleep 4
kill -0 "$node_pid"
ros2 run plotjuggler plotjuggler -n --disable_opengl \
  -l "$script_dir/inhouse_live.xml" --start_streamer DataStreamROS2 \
  --buffer_size 60 --window_title 'Inhouse IMU - Proposed vs VQF realtime' &
gui_pid=$!
wait "$gui_pid"
