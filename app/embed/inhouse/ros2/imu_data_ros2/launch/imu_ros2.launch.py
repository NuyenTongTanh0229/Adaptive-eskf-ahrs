import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess
from datetime import datetime
from launch.actions import ExecuteProcess, TimerAction

def generate_launch_description():
    share_dir = get_package_share_directory('imu_data_ros2')
    abs_param_path = os.path.join(share_dir, 'config', 'imu_config.yaml') # Corrected path to the parameter file

    print(f"Absolute parameter path: {abs_param_path}") # Debugging line to check the path

    if not os.path.exists(abs_param_path):
        print(f"Error: File not found at {abs_param_path}")

    imu_node = Node(
                package='imu_data_ros2',
                executable='imu_node',
                name='imu_node',
                output='both',
                parameters=[abs_param_path]
            )

    return LaunchDescription([
        imu_node
    ])
