# CSV

```bash
/usr/bin/python3 -B app/run_experiment/app_csv/run.py \
  --input samples.csv --config config/fusion.conf --output results/csv_experiment_01
```

Output gồm `result.csv`, `report.pdf`, `summary.json`, `fusion.conf`, `replay.log`
và `calibration.def` nếu đủ điều kiện học. Có thể dùng lại hiệu chuẩn bằng
`--calibration <file-đã-lưu>`.

`legacy/` lưu các helper CSV và `resulthandle.c` cũ để tra cứu; chúng không được
build vì dùng API Filter lịch sử. Đường chạy hiện tại là `run.py` và
`common/replay.c`.
