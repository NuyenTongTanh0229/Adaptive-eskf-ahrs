# Experiment applications

Điểm vào chung mới: `python3 app/run.py`; xem [hướng dẫn ứng dụng](../README.md).

Mỗi dataset có một thư mục `app_<dataset>` và điểm vào `run.py`.

So sánh ERF/VQF trên cả BROAD và Oxford bằng
`run_compare.py --output results/new_comparison --jobs 2`. Kết quả gồm CSV,
bảng RMSE, biểu đồ thanh ngang PNG/SVG và `comparison.pdf`. Xem
[giao thức Oxford](app_oxiod/README.md) về đồng bộ và căn chỉnh hệ trục.

- `app_broad/run.py`: đọc BROAD MAT, replay ERF, tính RMSE với optical reference,
  lưu `report.pdf`. Có thể chọn trial, chạy song song bằng `--jobs`, hoặc so với
  VQF đã chạy bằng `--vqf`.
- `app_csv/run.py`: đọc CSV chuẩn, replay ERF, lưu `report.pdf` gồm tư thế,
  bias và trạng thái. Không có reference thì không tính RMSE.
- `common/`: mã dùng chung ở lớp ứng dụng, gồm chương trình C replay, đọc
  config/CSV, lưu hiệu chuẩn và các hàm tạo trang PDF. Không chứa thuật toán filter.

Mỗi lần chạy cần một thư mục output mới. Các ứng dụng và các trial có file trạng
thái riêng, có thể chạy đồng thời mà không ghi đè nhau. CSV app có tùy chọn
`--calibration` để chủ động dùng lại một file hiệu chuẩn trước đó.

Muốn thêm dataset: tạo `app_<tên>/run.py`, chuyển dữ liệu về CSV chuẩn hoặc
`fusion_sample_t`, dùng `fusion_replay`/`fusion_process()`, rồi gọi các hàm trong
`common/report.py` để xuất báo cáo. Core trong `src/core` được giữ dùng chung.

CSV đầu vào có đúng header:

```text
time_s,dt_s,ax_g,ay_g,az_g,gx_rad_s,gy_rad_s,gz_rad_s,mx,my,mz,mag_fresh
```

Accel tính bằng g, gyro rad/s, mag cùng trục body, `dt_s` tính bằng giây.
`mag_fresh=1` cho mẫu mag mới, `0` cho mẫu giữ lại. Thời gian phải tăng dần.
