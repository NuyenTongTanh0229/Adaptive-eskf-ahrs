#!/usr/bin/env bash
set -eo pipefail
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/humble/setup.bash
export ROS_LOG_DIR="${ROS_LOG_DIR:-/tmp/cv7_ros_logs}"
exec ros2 launch microstrain_inertial_driver microstrain_launch.py \
  namespace:=/cv7 params_file:="$SCRIPT_DIR/cv7.yaml" "$@"
