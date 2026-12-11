#!/usr/bin/env python3
"""ROS 2 integration smoke test over a pseudo-terminal; no MCU required.
Run with ROS sourced: /usr/bin/python3 .../ros_bridge_smoke.py /path/to/imu_node
"""
import math
import os
import pty
import struct
import subprocess
import sys
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, MagneticField


def main():
    master, slave = pty.openpty()
    rclpy.init()
    node = rclpy.create_node('inhouse_bridge_test')
    imu = []
    mag = []
    node.create_subscription(Imu, '/imu/data_thingy', imu.append, qos_profile_sensor_data)
    node.create_subscription(MagneticField, '/imu/mag', mag.append, qos_profile_sensor_data)
    process = subprocess.Popen([
        sys.argv[1], '--ros-args', '-p', f'port:={os.ttyname(slave)}',
        '-p', 'calculate_gyro_bias:=false', '-p', 'convert_coordinate:=true'])
    # Known packet: identity orientation, +Z 1g, +X gyro, XYZ magnetic counts.
    packet = struct.pack('<H9h4d', 0x5AA5, 0, 0, 4096, 100, 0, 0,
                         100, 200, 300, 1., 0., 0., 0.)
    try:
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline and not (imu and mag):
            assert process.poll() is None, 'bridge exited'
            # Fragmented packets exercise streaming reassembly.
            os.write(master, packet[:7])
            time.sleep(.001)
            os.write(master, packet[7:])
            rclpy.spin_once(node, timeout_sec=.05)
        assert imu and mag, 'no ROS messages'
        message = imu[-1]
        assert math.isclose(message.linear_acceleration.z, -9.80665, abs_tol=1e-5)
        assert math.isclose(message.angular_velocity.x, 100*2000/32768*math.pi/180, abs_tol=1e-6)
        assert math.isclose(abs(message.orientation.x), 1., abs_tol=1e-6)
        assert message.header.frame_id == 'imu_link'
        field = mag[-1].magnetic_field
        assert math.isclose(field.x, 100*1.5e-7, abs_tol=1e-12)
        assert math.isclose(field.y, -200*1.5e-7, abs_tol=1e-12)
        assert math.isclose(field.z, -300*1.5e-7, abs_tol=1e-12)
        print('PASS: serial parameter, fragmented frames, ROS SI units and body rotation')
    finally:
        process.terminate()
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()
        node.destroy_node()
        rclpy.shutdown()
        os.close(master)
        os.close(slave)


if __name__ == '__main__':
    main()
