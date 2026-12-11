# CV7 và IMU inhouse trên ROS 2 Humble

Chạy từ thư mục gốc `imu_inhouse_9DOF`, mỗi lệnh launch ở một terminal.

## CV7

```bash
bash imu_data_ros/cv7_compare/run_cv7.sh
```

Config dùng USB serial cố định của CV7 số 6286.243639 (hiện là ttyACM1), ENU,
1000 Hz, frame `cv7_link`. Không lưu cấu hình vào flash thiết bị.
Topic: `/cv7/ekf/imu/data` (`sensor_msgs/msg/Imu`).
Config bật magnetometer aiding để chạy AHRS, publish `/cv7/imu/mag` ở 50 Hz
và `/cv7/ekf/status` ở 1 Hz. Adaptive filter giữ mức mặc định 2 / 15000 ms.
Để cảm biến đứng yên khi khởi động/reset để khởi tạo pitch/roll tốt.
`filter_enable_vertical_gyro_constraint` không được CV7-AHRS này hỗ trợ nên đã bỏ.
Config cũ tắt heading aiding được lưu ở `cv7_no_heading.yaml` để đối chiếu.

## IMU inhouse

```bash
source /opt/ros/humble/setup.bash
source imu_data_ros/imu_data_ros2/install/setup.bash
ros2 launch imu_data_ros2 imu_ros2.launch.py
```

Node hiện có đọc ttyACM0 ở 460800 baud, topic `/imu/data_thingy`, frame `imu_link`.
Node đang dùng bias trong `imu_config.yaml`. Trong source hiện tại, port serial
được hardcode trong constructor; đổi parameter `port` chưa đổi được cổng đọc.

## Kiểm tra và ghi lại cả hai

```bash
source /opt/ros/humble/setup.bash
ros2 topic hz /cv7/ekf/imu/data
ros2 topic hz /imu/data_thingy
ros2 bag record -o /tmp/imu_comparison /cv7/ekf/imu/data /cv7/ekf/status /imu/data_thingy
```

Chỉ chạy một driver trên mỗi cổng serial. Dừng bằng Ctrl+C.
Đổi tên thư mục bag nếu đã có bản ghi cùng tên.

Để so sánh orientation, cần cùng quy ước ENU/NED, cùng hướng lắp các trục
và ghép mẫu theo timestamp. `convert_coordinate` của inhouse hiện chỉ đổi dấu
accel/gyro Y,Z, không đổi quaternion, nên không dùng nó để chuyển orientation
NED sang ENU. CV7 đang tắt magnetometer và external heading aiding theo config
ban đầu trong `cv7_no_heading.yaml`; cấu hình mặc định mới bật magnetometer.
Với config mới, yaw tham chiếu Bắc từ (declination source 1). Cần hiệu chuẩn
magnetometer sau khi lắp và tránh nguồn nhiễu từ để heading đáng tin cậy.
Không coi chênh lệch yaw tuyệt đối giữa hai cảm biến là sai số ngay.
Kiểm tra riêng quy ước gia tốc (có/không trọng lực) trước khi lấy hiệu hai topic.

Đo thay đổi góc trong 30 giây (giữ cảm biến đứng yên):

```bash
source /opt/ros/humble/setup.bash
/usr/bin/python3 imu_data_ros/cv7_compare/check_drift.py
```

Dùng Python hệ thống vì Python trong Conda có thể không tương thích rclpy Humble.
Kết quả chỉ là biến thiên đầu/cuối, không phải phép đo drift chuẩn phòng thí nghiệm.
Góc Euler gần pitch +/-90 độ có thể làm roll/yaw biến đổi mạnh dù orientation
chỉ thay đổi ít.
