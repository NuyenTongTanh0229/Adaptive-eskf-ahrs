# Thí nghiệm BROAD: ERF / VQF / ground truth

Chạy từ thư mục gốc `/home/thanhnt/dev/ERF`.
Cần CMake, Make, compiler C/C++, Python có `numpy`, `scipy`, `matplotlib`.
Mã nguồn VQF phải có tại `vqf/vqf/cpp` (đã có trong workspace hiện tại).

## Chạy toàn bộ 39 trial

```bash
make build
python3 -m pip install -r app/requirements.txt
python3 -B app/run_experiment/app_broad/run.py \
  --output Results/broad_experiment_01 --jobs 2
```

Chỉ cần cài dependency Python một lần. Nếu môi trường conda hiện tại thiếu
package, cài bằng lệnh trên trong chính môi trường đó. Lần chạy tiếp theo chọn
thư mục output mới; chương trình không ghi đè thí nghiệm đã có.

Mặc định: `data/broad/data_mat`, `config/config.conf`, `build/bin/fusion_replay`.
Chương trình tự biên dịch VQF local bằng `g++`, rồi chạy ERF và VQF với cùng
chuỗi cảm biến và dt gốc. Cả hai dùng DOF theo config (6 hoặc 9), khởi tạo
độc lập cho mỗi trial. VQF dùng tham số C++ mặc định: tauAcc=3 s, tauMag=9 s.
Ground truth không được đưa vào bộ lọc.

## Đầu ra tự sinh

| Đường dẫn trong output | Nội dung |
|---|---|
| `angle_errors.csv` | Mỗi dòng một trial; RMSE roll/pitch/yaw của ERF và VQF, đơn vị độ; dòng cuối `MEAN` |
| `summary.csv` | Đầy đủ RMSE Euler, tổng, heading, nghiêng; cả pha chuyển động và sau warmup; dòng cuối `MEAN` |
| `summary.json` | Metric và thông tin từng trial để xử lý tiếp bằng code |
| `comparisons/<trial>.png`, `.svg` | Ba hàng roll/pitch/yaw: ERF, VQF và optical ground truth theo thời gian |
| `bars/<trial>_angles.png`, `.svg` | Thanh ngang so sánh RMSE roll/pitch/yaw của ERF và VQF cho từng trial |
| `bars/*_rmse_deg.png`, `.svg` | Sáu biểu đồ thanh ngang, mỗi biểu đồ so sánh tất cả trial và dòng trung bình |
| `report.pdf` | Trang tổng hợp, biểu đồ thanh ngang và hình so sánh từng trial |
| `erf/`, `vqf/` | CSV đầu ra estimator theo từng mẫu |
| `fusion.conf`, `fusion_replay`, `settings.json`, `source/` | Config, executable, cách chấm điểm và mã nguồn được lưu cùng thí nghiệm |
| `calibration/`, `logs/` | Trạng thái hiệu chuẩn và log ERF riêng từng trial |

Chấm điểm mặc định trên các mẫu optical hợp lệ thuộc pha chuyển động và
`t >= 30 s`. `--warmup 30` chỉ loại khỏi điểm số, không bỏ mẫu khỏi filter.
Output NED của ERF được đổi về ENU bằng phép đổi cơ sở cố định. Không fit yaw
hay căn chỉnh bằng reference. Mọi metric dùng toàn bộ mẫu, hình đường chỉ lấy
khoảng 6000 điểm mỗi đường để giảm kích thước file.

Roll/pitch/yaw theo quy ước Euler ZYX. Sai số mỗi thành phần được wrap về
`[-180,180)` trước khi tính RMSE. Gần pitch ±90°, Euler có thể có bước nhảy;
metric quaternion tổng/nghiêng được giữ trong `summary.csv` để xem cùng.
`MEAN` là trung bình cộng RMSE của các trial, mỗi trial có trọng số như nhau;
không phải RMSE gộp theo số mẫu.

## Chạy một trial hoặc đổi tùy chọn

```bash
python3 -B app/run_experiment/app_broad/run.py \
  --trial 01_undisturbed_slow_rotation_A \
  --output Results/broad_single_01 --jobs 1
```

Có thể lặp `--trial` để chọn nhiều trial. Các tùy chọn khác:

```bash
python3 -B app/run_experiment/app_broad/run.py \
  --data data/broad/data_mat --config config/config.conf \
  --exe build/bin/fusion_replay --warmup 30 \
  --output Results/broad_custom_01 --jobs 2
```

Nếu đã có CSV VQF ENU 9DoF theo đúng timestamp và dữ liệu, có thể dùng
`--vqf <thư-mục-chứa-CSV>` để tái sử dụng. Mặc định không cần tùy chọn này.
Các metric của run vẫn được tính lại từ CSV và ground truth.

## Kiểm tra công thức báo cáo

```bash
python3 -B app/run_experiment/app_broad/test_experiment_report.py
```

Các script phân tích/tuning lịch sử vẫn nằm trong thư mục này; `run.py` là
điểm vào chính cho báo cáo so sánh mới.
