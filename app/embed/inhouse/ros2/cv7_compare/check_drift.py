"""Report 30-second RPY change. Keep the device stationary during measurement."""
import math
import time
import rclpy
from sensor_msgs.msg import Imu
from rclpy.qos import qos_profile_sensor_data

rclpy.init()
node = rclpy.create_node('cv7_drift_check')
samples = []

def callback(msg):
    q = msg.orientation
    x, y, z, w = q.x, q.y, q.z, q.w
    roll = math.atan2(2*(w*x+y*z), 1-2*(x*x+y*y))
    pitch = math.asin(max(-1, min(1, 2*(w*y-z*x))))
    yaw = math.atan2(2*(w*z+x*y), 1-2*(y*y+z*z))
    samples.append((time.monotonic(), *map(math.degrees, (roll, pitch, yaw))))

subscription = node.create_subscription(Imu, '/cv7/ekf/imu/data', callback, qos_profile_sensor_data)
end = time.monotonic() + 30
while time.monotonic() < end:
    rclpy.spin_once(node, timeout_sec=0.1)
if samples:
    first, last = samples[0], samples[-1]
    print('samples:', len(samples), 'duration_s:', last[0]-first[0])
    print('first_rpy_deg:', first[1:], 'last_rpy_deg:', last[1:])
    print('wrapped_delta_rpy_deg:', [(last[i]-first[i]+180)%360-180 for i in range(1, 4)])
    print('Only interpretable as drift when stationary; Euler angles are ambiguous near pitch +/-90 degrees.')
else:
    print('NO DATA')
node.destroy_node()
rclpy.shutdown()
