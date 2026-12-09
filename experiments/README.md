# RPCN A2 experiment: three IMU motion models, with and without A1 calibration

Compares 2D constant velocity (2D-CV), 2D acceleration integration (2D-ACC) and 3D inertial mechanization (3D-INS), each on raw and A1-calibrated IMU data. No filtering, ZUPT, closure forcing or parameter tuning is used.

## Data
Group 14 bags (not included, read-only mounted in Docker from `RPCN_A2_PDR/data/raw/Group_14/`), checked with `rosbag info`:

| Dataset | Bag | Collector | IMU |
|---|---|---|---|
| D1 | `_202611301634.46.bag` | male group member | none (no IMU topic) |
| D2 | `_202611301638.46.bag` | male group member | `/imu/data`, 16367 msgs, ~100 Hz, 163.7 s |
| D3 | `_202611301703.04.bag` | female group member | none (no IMU topic) |

Only **D2** contains IMU data, so only D2 is used (6 experiments, not 18). The planned main case D3 is unavailable. D2 was not collected by the report author: route, stops, turns and start/end pose are unknown. No D3 information is applied to D2. See `data/dataset_info.csv`.

## Calibration (A1, given, not re-estimated)
`f_cal = (f_raw - ba)/(1 + sa)`, `omega_cal = (omega_raw - bg)/(1 + sg)`, per axis.
- ba = [-0.0253, 0.0546, 0.0125] m/s^2
- sa = [156e-6, -582e-6, 58e-6]
- bg = [-0.00503, -0.00037, -0.00287] rad/s
- sg = [0, 0, 0] (not estimable in A1, set to zero; not known to be zero)

## Scripts (run from this folder, in this order)
```bash
# 0. export from the bag (Docker, ROS Noetic, bag mounted read-only)
docker run --rm -v ~/wanting/RPCN_A2_PDR/data/raw/Group_14:/bags:ro -v $PWD:/work rpcna_learning:latest \
  bash -c "source /opt/ros/noetic/setup.bash; rostopic echo -b /bags/_202611301638.46.bag -p /imu/data > /work/data/D2/imu_ros.csv"
python scripts/01_extract_imu.py     # imu_ros.csv -> imu_raw.csv (header stamp, checks printed)
python scripts/02_calibrate_imu.py   # imu_raw.csv -> imu_calibrated.csv
python scripts/05_plot_results.py    # first run: only Figure 7 (raw IMU), used to propose candidate intervals
python scripts/03_integrate_imu.py   # six trajectories E1-E6
python scripts/04_evaluate.py        # metrics.csv, calibration_comparison.csv
python scripts/05_plot_results.py    # Figures 1-7
```
Python needs numpy, pandas, scipy, matplotlib.

## Files
- `data/D2/imu_ros.csv` (raw ROS export), `imu_raw.csv`, `imu_calibrated.csv`
- `data/dataset_info.csv`, `data/evaluation_intervals.csv` (all intervals `confirmed=False`)
- `results/D2/E1_2D_CV_raw.csv` ... `E6_3D_INS_calibrated.csv`: trajectories (`z`, `vz` are NaN for 2D models = not estimated)
- `results/metrics.csv` (one row per experiment), `results/calibration_comparison.csv` (one row per model and metric)
- `results/D2/Fig1..Fig7_*.png/.pdf` (1 calibrated, 2 uncalibrated, 3 raw vs calibrated in horizontal frame, 4 heading, 5 speed, 6 vertical position (3D), 7 raw IMU)

## Initialization and assumptions
- Time: IMU header stamps, `dt[k] = (t[k+1]-t[k])/1e9`; no resampling. N samples -> N-1 intervals, N states.
- Start position 0. 2D models: initial heading 0 (X axis = initial forward); assume device level, IMU X forward, Z vertical (assumptions, not verified).
- 2D-CV: speed 1 m/s along heading. 2D-ACC: initial velocity 0, no gravity compensation.
- 3D-INS: initial velocity 0 (no static initial phase; this is an assumption). Gravity-aligned frame, g = [0, 0, -9.81255]. Initial attitude: roll = -3.26 deg, pitch = 1.47 deg taken from the first `/imu/data` orientation quaternion, heading set to 0 (device yaw 170.8 deg discarded). The quaternion is assumed to be body-to-ENU (ROS convention); consistency check: R(q)·f averaged over the first 3 s and last 5.6 s is ~[0, 0, +9.8] m/s^2. Later quaternions are not used. Raw and calibrated runs use the identical initial attitude.
- `p_first = R_initial^T (p_world - p_world[0])`; `x_first, y_first, z_first` columns; the first IMU frame is tilted, so its X-Y plane is not exactly horizontal.
- Heading from `atan2(R[1,0], R[0,0])`, unwrapped.

## Missing information (needs manual confirmation)
- Whether the D2 route is closed and start/end heading and height are equal: until confirmed, D_xy, heading closure and D_z are estimated displacements only and `improvement_percent` is N/A.
- Candidate stationary (S1 0-4 s, S2 157-163.6 s) and turn windows (T1-T8) in `data/evaluation_intervals.csv` come from raw gz/|a|/|omega| only, all `confirmed=False`. T1 and T5 have window gz integrals of about -173 deg and +198 deg, so their reference is N/A (not ±90). Turn RMSE and stationary metrics are therefore N/A. Set `confirmed=True` and rerun `04_evaluate.py` + `05_plot_results.py` once reviewed.
- 3D-INS initial velocity/attitude and the quaternion frame definition are assumptions.
