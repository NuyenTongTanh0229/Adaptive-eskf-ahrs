# ERF — Adaptive ESKF Orientation Estimation

ERF is a portable C11 library that estimates the 3D orientation of an IMU
(accelerometer + gyroscope, plus magnetometer when available). It uses an
error-state Kalman filter (ESKF) with online noise adaptation. It is
benchmarked against [VQF](https://github.com/dlaidig/vqf) on four public
datasets that have optical ground truth.

## Algorithm

- **State:** a six-state right-error ESKF (3 attitude errors + 3 gyro bias
  states) around a nominal quaternion.
- **Gravity update:** the accelerometer is low-pass filtered in a gyro-only
  frame (`ekf.gravity_observation_tau`). Its measurement noise R is inflated
  by `|a|-1` and by the estimated linear acceleration.
- **Heading update:** a scalar heading measurement from the magnetometer.
  Tilt uncertainty is added to R. An innovation-based confidence check
  (chi-square 90 %→99 % NIS ramp) down-weights outliers.
- **Magnetic disturbance handling:** a norm/dip gate around a learned field
  reference. When a new field stays consistent for long enough while the
  sensor rotates, it is accepted as the new reference. After
  `mag_max_reject_time` of continuous rejection, the filter forces a recovery.
- **Rest detection and noise learning:** rest is detected with chi-square
  tests on the gyro, accelerometer and magnetometer residuals. During qualified
  rest windows the filter learns sensor variances and corrects gyro bias
  directly. A separate startup phase initialises the gyro bias, and this phase
  rejects constant-rate yaw rotation.
- **Modes:** 6-DoF (no magnetometer) or 9-DoF. The output frame is ENU or NED.

Main sources:

| Path | Content |
|---|---|
| `src/fusion.h` | Public API |
| `src/core/Eskf.c` | ESKF predict / gravity / heading / bias updates |
| `src/core/adaptive_noise.c` | Rest detection, noise learning, magnetic gate |
| `src/core/filter.h` | Fixed statistical thresholds and numerical limits |
| `src/config/fusion_option_fields.def` | Runtime parameters: defaults and valid ranges |
| `src/pipeline/` | Calibration and processing pipeline |
| `config/config.conf` | Tuned runtime profile used for the results below |
| `app/run_experiment/` | Dataset adapters, replay tools, VQF baseline, reports |
| `app/embed/` | Embedded integration example |

## Results

These results compare ERF with causal VQF (default parameters, 9-DoF) on the
recording selection used in the VQF paper (section 3.1): 149 recordings,
0 failures. The metric is orientation RMSE in degrees. Per-recording errors are
aggregated with sample weights. *Total* is the SO(3) quaternion angle error.
Roll, pitch and yaw use XYZ Euler angles.

| Dataset | Model | Recordings | Total | Heading | Tilt | Roll | Pitch | Yaw |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| BROAD | **ERF** | 39 | **2.299** | **2.186** | 0.714 | **0.841** | 0.492 | **2.270** |
| BROAD | VQF | 39 | 2.324 | 2.229 | **0.657** | 0.872 | **0.429** | 2.331 |
| OxIOD | ERF | 71 | 8.844 | 8.450 | 3.377 | 2.996 | 1.719 | 8.340 |
| OxIOD | **VQF** | 71 | **8.434** | **8.096** | **3.175** | **2.787** | **1.692** | **7.986** |
| RepoIMU (T-Stick) | **ERF** | 21 | **1.791** | **1.506** | 0.969 | 1.582 | 0.806 | **2.141** |
| RepoIMU (T-Stick) | VQF | 21 | 1.812 | 1.562 | **0.919** | **1.550** | **0.767** | 2.165 |
| Sassari | ERF | 18 | 3.172 | 2.721 | **1.631** | **2.024** | **1.165** | 3.246 |
| Sassari | **VQF** | 18 | **2.975** | **2.464** | 1.667 | 2.199 | 1.177 | **3.151** |

**Summary:** ERF is better on BROAD and RepoIMU. VQF is better on OxIOD and
Sassari, and those gaps come mostly from heading. Across all 149 recordings,
the sample-weighted total RMSE is 6.65° for ERF and 6.36° for VQF.

**Evaluation protocol:**

- BROAD is evaluated in absolute ENU.
- OxIOD and RepoIMU use a heading/world registration and a mounting offset,
  both estimated from the initial segment only.
- Sassari uses a world registration estimated from the initial segment.
- Reference rows that are NaN are not scored.
- The evaluation never fits a transform over the full recording.

Full output is in `Results/final/`:

- `summary.csv`: the table above.
- `metrics_per_recording.csv`: metrics for each recording.
- `<dataset>/error/*.png`: error plots.
- `<dataset>/compare/*.png`: plots of ground truth vs. ERF vs. VQF.
- `<dataset>/result/*.csv`: full-rate estimates.
- `config.conf`, `manifest.json`: the configuration used and source hashes,
  for reproducibility.

## Datasets

Download each dataset and place it under `data/` with the layout shown below.
`data/` is git-ignored.

| Dataset | Download | Expected location |
|---|---|---|
| BROAD — Berlin Robust Orientation Estimation Assessment Dataset | <https://github.com/dlaidig/broad> (paper: <https://doi.org/10.3390/data6070072>) | `data/broad/data_mat/*.mat` |
| OxIOD — Oxford Inertial Odometry Dataset | <http://deepio.cs.ox.ac.uk/> (paper: <https://arxiv.org/abs/1809.07491>) | `data/Oxford Inertial Odometry Dataset/<handbag\|handheld\|pocket\|...>/dataN/syn/imuN.csv` |
| RepoIMU | <https://github.com/agnieszkaszczesna/RepoIMU> | `data/RepoIMU/TStick/*.csv` (and `data/RepoIMU/Pendulum/`) |
| Sassari — MIMU Optical Sassari Dataset | <https://github.com/marcocaruso/mimu_optical_dataset_caruso_sassari> (also on IEEE DataPort: <https://doi.org/10.21227/b23b-rx94>) | `data/Sassari/{slow,medium,fast}_v5.mat` |

Other requirements:

- **VQF baseline source:** clone <https://github.com/dlaidig/vqf> into
  `vqf/` at the repository root. The runner compiles
  `vqf/vqf/cpp/vqf.cpp` automatically.
- **OxIOD access:** you must submit a request form on the dataset page before
  you can download it.

## Build

You need CMake ≥ 3.12, Make and a C11 compiler. Python is not needed to build
the library.

```sh
make build                      # Release build
make build JOBS=8               # parallel build
make build BUILD_DIR=build/debug BUILD_TYPE=Debug
```

The build produces:

- `build/libfusion.a`: the core library.
- `build/libfusion_embedded.a`: the embedded integration example.
- `build/bin/fusion_replay` and `build/bin/fusion_cli`: command-line tools.

If the build fails, the logs are in `build/configure.log` and
`build/build.log`.

To build and run the tests (requires Python 3, numpy and scipy):

```sh
make build CMAKE_ARGS=-DBUILD_TESTING=ON
ctest --test-dir build --output-on-failure
```

## Running the benchmark

Install the Python dependencies:

```sh
pip install numpy scipy matplotlib openpyxl
```

Run every dataset. This reproduces the table above in about 2 minutes:

```sh
python3 app/run_experiment/run.py --selection vqf-paper --dataset all \
    --config config/config.conf --output Results/final
```

Run a single dataset:

```sh
python3 app/run_experiment/run.py --dataset broad   --config config/config.conf --output Results/broad
python3 app/run_experiment/run.py --dataset oxiod   --config config/config.conf --output Results/oxiod
python3 app/run_experiment/run.py --dataset repoimu --config config/config.conf --output Results/repoimu
python3 app/run_experiment/run.py --dataset sassari --config config/config.conf --output Results/sassari
```

Useful options:

- `--limit N`: process only N recordings per dataset, for a quick smoke test.
- `--selection all`: use every eligible recording instead of the VQF-paper
  subset.
- `--resume`: continue an interrupted run.

## Configuration

`config/config.conf` is read at runtime, so you do not need to rebuild after
changing it.

- Every key, its default value and its valid range are defined in
  `src/config/fusion_option_fields.def`.
- Unknown keys and out-of-range values are rejected.
- Fixed chi-square thresholds and variance ceilings are defined in
  `src/core/filter.h`.

## Using the library

```c
#include "fusion.h"
```

1. Create options with the defaults, or load them from a config file.
2. Initialise the filter context.
3. Call the process function once for each sample, passing gyro (rad/s),
   accel (g), mag (any unit) and dt (s).
4. Read the output quaternion and gyro bias.

See `app/embed/` for a callback-based integration example and
`app/run_experiment/common/replay.c` for a complete CSV replay tool.
