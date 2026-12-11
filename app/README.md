# ERF without auxiliary motion acceleration

The auxiliary motion_accel module, its state, linear-acceleration outputs,
startup/compensation logic, covariance synchronization and motion.* config keys
have been removed. Native bias estimation, sensor-noise learning, magnetic
rejection and gyro-frame gravity low-pass observations remain.

Adaptive noise uses the main attitude propagated by unbiased gyro as its gravity
prior. This is an uncertainty residual, not a separate acceleration estimator.

Run ERF / VQF comparison on all 149 selected recordings:

```bash
python app/run_experiment/run.py --selection vqf-paper --dataset all --config config/config.conf --output Results/no_motion_accel_vqf_20261111
```

Config has 30 numeric tuning options plus frame and DOF. Removed motion.* keys
are rejected. Rebuild C callers because Filter/options struct layouts changed.
Legacy historical component patch tools target older source snapshots and are
not applicable to this reduced core. Existing Results remain untouched.

## Previous application documentation

# Chạy và đánh giá filter

Điểm vào chính: **`python3 app/run.py`**. Chạy từ bất kỳ thư mục nào; mặc định
đọc `data/`, dùng `config/config.conf`, tự build `fusion_replay`, chạy ERF và
VQF rồi xuất `Results/`. Cần CMake, trình biên dịch C/C++, nguồn local `vqf/`
và các thư viện Python trong `app/requirements.txt`.

```bash
python3 -m pip install -r app/requirements.txt
python3 app/run.py                           # toàn bộ BROAD và OxIOD
python3 app/run.py --dataset broad --output Results_broad
python3 app/run.py --dataset oxiod --output Results_oxiod
python3 app/run.py --limit 1 --output /tmp/fusion_smoke
python3 app/run.py --select 'slow walking' --dataset oxiod --output Results_slow
```

`--jobs 3` chạy các recording và xuất hình song song. `--data` chọn thư mục dữ
liệu khác, `--config` chọn cấu hình, `--warmup` mặc định 30 giây. Đường dẫn mặc
định tính từ repository. `--limit N` lấy N recording đầu **mỗi dataset**.
Nếu thư mục dataset đầu ra đã tồn tại, chọn `--output` khác để giữ kết quả cũ.

```text
Results/
  broad/
    csv_results/
      per_record_errors.csv
      total_errors.csv
      <recording>/
        erf_raw.csv
        vqf_raw.csv
        comparison_enu.csv
        errors.csv
        metadata.json
    visualize/
      total_errors.png
      optical_errors_01.png ...
      <recording>_roll_pitch_heading.png
      <recording>_orientation_errors.png
    summary.log
    config_used.conf
    index.html
  oxiod/                         # cấu trúc tương tự
  .runs/<run-id>/                 # cache tái lập: mã nguồn, binary, config,
                                 # calibration riêng, log và scores full-rate
```

`visualize/` chỉ chứa ảnh PNG tạo bằng Matplotlib, không có thư mục con hay PDF.

Mở `Results/<dataset>/index.html` để xem danh sách hình và CSV.
`comparison_enu.csv` chứa quaternion wxyz, roll/pitch/heading của reference,
ERF, VQF; sai số vật lý total/heading/tilt; cờ valid và evaluation mask.
Đây là dữ liệu đã chuyển sang ENU và căn chỉnh khi giao thức yêu cầu.
`*_raw.csv` giữ kết quả filter trước căn chỉnh; ERF dùng frame trong config,
VQF dùng ENU. Metadata lưu DOF, frame, nguồn và phép căn chỉnh từng recording.

`total_errors.csv` và `summary.log` dùng **sample-pooled RMSE**. Loss tổng là
`mean(total quaternion angular error²)`, đơn vị deg²; `sum_squared_total_deg2`
lưu tổng bình phương, `scoring_samples` là mẫu số. Có thêm mean-record RMSE
để tránh nhầm hai cách gộp. Bảng mỗi recording có cả RMSE roll/pitch/yaw, dùng
hiệu góc wrap về [-180,180). Các góc Euler gần singularity có thể khác nhiều
trong khi tư thế quaternion gần nhau; bảng tổng ưu tiên sai số quaternion.
Tính toán/CSV dùng toàn bộ mẫu; `--max-points` chỉ giảm số điểm vẽ.

## Giao thức riêng theo dataset

- **BROAD:** chỉ đọc MAT ở `broad/data_mat`; giữ sampling rate gốc. Chấm mẫu
  optical hợp lệ, thuộc movement, sau warmup. Absolute ENU, không fit yaw.
- **OxIOD:** chỉ đọc `**/syn/imu*.csv` để tránh lặp raw/syn; tự chọn mapping
  iOS/Android. Chỉ chọn cặp Vicon `vi*.csv`/`hand*.csv` (132 bản ghi trong
  dữ liệu hiện có); loại Tango và các file không có Vicon. Dùng lưới đồng bộ 100 Hz vì timestamp bị làm tròn.
  Mounting và độ lệch thời gian cố định được fit từ gyro/pose trên prefix;
  chỉ nhận time offset khi giảm residual ít nhất 20% trên cả fit và các block
  kiểm tra riêng trong prefix. Nội suy quaternion tham chiếu, không extrapolate
  hay nối qua reference không hợp lệ. Yaw offset cũng chỉ fit trên prefix.
  Tất cả tham số giữ cố định khi chấm phần sau.
- **Căn chỉnh OxIOD:** bắt buộc đổi marker → IMU và kiểm tra time offset trước
  khi chấm; không căn chỉnh được thì ghi `ran_unscored`. Xem quaternion mounting,
  time offset và residual từng bản ghi trong `csv_results/reference_alignment.csv`.
- `ekf.DOF = 6/9` áp dụng cho cả ERF và VQF. VQF 6D không cập nhật mag;
  6 trục không có heading tuyệt đối. `ekf.frame = ENU/NED` áp dụng cho raw ERF;
  chấm điểm luôn đổi về ENU. Không dùng reference để cập nhật filter.

Recording thiếu tham chiếu dùng được vẫn có raw CSV và metadata giải thích
`ran_unscored`; không tạo điểm số giả. Lỗi replay làm lệnh trả mã khác 0 và giữ
chi tiết trong `.runs/<run-id>/failures.json`.

Có thể xuất lại hình/CSV từ cache đã chạy mà không chạy filter lại:

```bash
python3 app/run.py --from-run Results/.runs/<run-id> --output Results_export
```

Lệnh này dùng warmup của cache, xuất mọi recording trong cache (có thể chọn
`--dataset`). Cấu hình và binary của cache là nguồn kết quả, không phải cấu
hình hiện tại. Nếu quá trình xuất hình bị ngắt, chọn output mới và dùng
`--from-run` để xuất lại.

## Bố trí mã ứng dụng

- `run.py`: CLI và điều phối xuất kết quả theo cấu trúc trên.
- `run_experiment/app_broad/dataset.py`: adapter BROAD MAT.
- `run_experiment/app_oxiod/dataset.py`: adapter OxIOD và đăng ký reference.
- `run_experiment/run_compare.py`: engine replay song song, cache và scoring.
- `run_experiment/common/`: I/O C, binding VQF và hàm chấm/vẽ dùng chung.
- `run_experiment/app_csv/run.py`: replay CSV chuẩn khi không có reference.
- Các script tuning/so sánh thí nghiệm cũ vẫn giữ để tái lập lịch sử; không cần
  gọi chúng cho luồng chạy chung. `embed/` chứa tích hợp firmware riêng.

Kiểm tra: `python3 -B app/test_app.py`; kiểm tra DOF core:
`ctest --test-dir build -R '^dof$' --output-on-failure`.
