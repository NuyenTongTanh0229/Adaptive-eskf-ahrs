#!/usr/bin/env python3
"""Run with ROS sourced and ROS_DOMAIN_ID=71, passing fusion_compare_node path."""
import math
import os
import pty
import struct
import subprocess
import sys
import threading
import time

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu


def main():
    master, slave = pty.openpty()
    rclpy.init()
    node = rclpy.create_node('live_compare_smoke')
    received = {name: [] for name in ('proposed', 'vqf', 'data_raw')}
    subscriptions = [node.create_subscription(
        Imu, '/imu/' + name, messages.append, qos_profile_sensor_data)
        for name, messages in received.items()]
    process = subprocess.Popen([sys.argv[1], '--ros-args', '-p',
                                'port:=' + os.ttyname(slave),
                                '-p', 'sample_rate_hz:=500.0'])
    stop = threading.Event()

    def stream():
        # Fragmented multi-frame batches: level, stationary, magnetic north +Y.
        packet = struct.pack('<H9h4d', 0x5AA5, 0, 0, 4096,
                             0, 0, 0, 0, 267, -100, 1., 0., 0., 0.)
        while not stop.is_set():
            os.write(master, packet[:7])
            os.write(master, packet[7:] + packet * 4)
            stop.wait(.01)

    thread = threading.Thread(target=stream)
    thread.start()
    try:
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline and min(map(len, received.values())) < 30:
            assert process.poll() is None, 'estimator exited'
            rclpy.spin_once(node, timeout_sec=.02)
        assert min(map(len, received.values())) >= 30, 'missing live output'
        for name in ('proposed', 'vqf'):
            q = received[name][-1].orientation
            assert all(math.isfinite(v) for v in (q.w, q.x, q.y, q.z))
            assert math.isclose(sum(v*v for v in (q.w, q.x, q.y, q.z)), 1., abs_tol=1e-4)
            assert abs(q.x) < .01 and abs(q.y) < .01, 'stationary tilt mismatch'
            stamps = {(m.header.stamp.sec, m.header.stamp.nanosec) for m in received[name]}
            if name == 'proposed':
                proposed_stamps = stamps
            else:
                assert len(stamps & proposed_stamps) >= 20, 'outputs are not synchronized'
        raw = received['data_raw'][-1]
        assert math.isclose(raw.linear_acceleration.z, 9.81, abs_tol=1e-5)
        assert raw.orientation_covariance[0] == -1
        print('PASS: fragmented/batched serial, both unit quaternions, level tilt, synchronized ROS stamps and SI units')
    finally:
        stop.set()
        thread.join()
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
