# D2 extension: device-attitude integration and ZUPT 

## Purpose
Explain the large D2 integration drift of the six baseline runs (E1-E6, unchanged) and test two modifications:
(A) device orientation quaternion for rotation and gravity compensation, (B) zero-velocity updates (ZUPT) in conservative quiet candidates.
Allowed inputs per the course assignment: IMU data extracted from the rosbag (`/imu/data`). No other sensor, no ground truth, no closure.

## Commands (run from `experiments_extension/`, conda env `calib`; full chain in README)
```
python scripts/04_evaluate.py                 # fixed (isfinite reference check, zero-duration error, stale-output cleanup)
python scripts/06_attitude_aided.py           # stage 1: A1/A2 + quaternion checks + gyro-vs-device attitude difference
python scripts/07_stationary_zupt.py          # stage 2: quiet candidates, sensitivity, Z1/Z2 (ZUPT)
python scripts/08_validate_integration.py     # 24 known-motion / extraction / calibration checks
python scripts/09_compare_extensions.py       # comparison table, drift budget, Figures 8-12
```
Baseline check: re-running 01-04 in this folder (03 only gained an `if __name__` guard; 04 has the fixes) reproduces E1-E6, `metrics.csv` and `calibration_comparison.csv` byte-identical to `experiments/results` (checked with cmp).

## Parameters
A1 calibration unchanged (ba, sa, bg, sg = 0). g = 9.81255 m/s^2. Device attitude: `/imu/data` orientation (x,y,z,w), world frame rotated about Z so the initial heading is 0 (same as E5/E6). Initial velocity 0 and initial position 0 (**assumption**, not confirmed).
Quiet rule (raw IMU, 1 s window): std|a| < 0.20 m/s^2, mean|omega| < 0.08 rad/s, |mean|a| - g| < 0.30 m/s^2, run >= 2 s, shortened by 0.5 s each side. Thresholds were set by eye from the two clusters in Fig 8 (hypothesis: reasonable, not tuned on the outcome); sensitivity in `stationary_threshold_sensitivity.csv`.
ZUPT = hard reset: v := 0 and state held inside candidates; no position/closure information is used.

## Data
D2 only: `_202611301638.46.bag`, 16367 `/imu/data` samples, 163.66 s.

## Key numbers (estimated displacements; no ground truth, closure not confirmed)
| Run | Horizontal end displacement (m) | Vertical end displacement (m) | Horizontal speed at 156.8 s (m/s) | Total heading change (deg) |
|---|---|---|---|---|
| E5 3D-INS raw (gyro attitude) | 8275.3 | 683.8 | 133.5 | -27.5 |
| E6 3D-INS calibrated | 2794.1 | 21.7 | 35.7 | -1.2 |
| A1 device attitude, raw acc | 399.5 | 158.7 | 3.69 | -32.9 |
| A2 device attitude, calibrated acc | 506.9 | 4.7 | 3.55 | -32.9 |
| Z1 A1 + ZUPT | 379.0 | 145.2 | 0 (reset) | -32.9 |
| Z2 A2 + ZUPT | 486.0 | 4.2 | 0 (reset) | -32.9 |
Baseline 2D-CV 10.2/11.3 m and 2D-ACC 528.0/718.2 m are unchanged (see `experiments/results/metrics.csv`).

Attitude check (`attitude_checks.csv`): quaternion order x,y,z,w, unit norm; identical values and header stamps to `/filter/quaternion` (max diff 0.0 over 16366 matched stamps, one-off check); rates derived from R^-1 R' correlate 0.997-0.998 with the gyro (world-frame definition: x,y ~0) -> R(q) is body->world; mean R f in quiet windows is ~[0,0,+9.82] (raw 9.822/9.824, calibrated 9.812/9.813 vs g 9.81255).
Gyro-integrated attitude minus device attitude at the end: tilt 2.3 deg (raw) / 1.0 deg (calibrated); heading 5.4 deg (raw) / 31.7 deg (calibrated). Total heading change: device -32.9, gyro raw -27.5, gyro calibrated -1.2 deg. This is a difference between estimates (see Fig 12).

Drift budget (`drift_budget_residual_acceleration.csv`, analytic 0.5*b*T^2 with T = 163.7 s, assumes the window is truly at rest):
| Window | accel | horizontal residual (m/s^2) | vertical residual (m/s^2) | 0.5 b_h T^2 (m) | 0.5 b_v T^2 (m) |
|---|---|---|---|---|---|
| 0-3 s | raw | 0.049 | 0.009 | 662 | 124 |
| 0-3 s | calibrated | 0.030 | -0.001 | 408 | 7 |
| 156.8-162.7 s | raw | 0.069 | 0.012 | 918 | 164 |
| 156.8-162.7 s | calibrated | 0.112 | 0.001 | 1505 | 14 |

Stationary candidates (`experiments_extension/data/stationary_candidates_D2.csv`): only C1 = 156.8-162.7 s (std|a| 0.059, mean|omega| 0.033). The start window 0-4 s is NOT detected by the rule (mean|omega| ~0.04-0.10 straddles 0.08); it appears only with W_MEAN = 0.12. All stay "candidate (unconfirmed)".
Validation: 24 of 24 checks pass (`experiments_extension/results/validation/validation_tests.csv`): static, constant velocity, constant acceleration, tilted static, constant angular rate, circle, ZUPT block, calibration formula/units, extraction. Negative control: tilted static 11 deg -> 2D-ACC makes 95 m of false horizontal displacement in 10 s while 3D-INS stays at 0.

## Figures
Fig8_stationary_detection, Fig9_trajectory_comparison, Fig10_speed_comparison, Fig11_vertical_position_comparison, Fig12_attitude_difference (PNG + PDF, 300 dpi).

## Conclusions (evidence strength)
1. Vertical drift is mostly accelerometer z bias (strong, quantitative): raw z residual 0.009-0.012 m/s^2 predicts 124-164 m; observed A1 z displacement 158.7 m. After A1 calibration the residual is ~0.001 m/s^2 and z displacement 4.7 m (A2). Same for E5 -> E6 (684 -> 22 m).
2. Replacing gyro attitude by device attitude cuts the horizontal end displacement from 8275/2794 m to 400/507 m, so most of the 3D-INS baseline blow-up is consistent with gyro-integrated tilt error: tilt difference to the device attitude reaches 13.7 deg (mean 6.0) for raw gyro and 2.2 deg (mean 1.5) for calibrated gyro, i.e. false horizontal acceleration up to ~g*sin(tilt) = 2.3 / 0.37 m/s^2; the A1 gyro bias correction visibly reduces it (strong for "attitude matters", but the device attitude is itself an internal fusion output, not truth). It cannot be used to validate the A1 gyro calibration: A1/A2 use no gyro data.
3. 400-500 m horizontal displacement remains with device attitude. A residual horizontal acceleration of 0.03-0.11 m/s^2 (equivalent to 0.2-0.7 deg tilt error or a horizontal accel bias) explains this scale (analytic, medium evidence). It cannot be separated into accel bias vs attitude error with these data. Calibrated horizontal residual is larger than raw in the end window (0.112 vs 0.069) - A1 did not reduce horizontal residual there (hypothesis: x/y bias differs between A1 and D2 conditions).
4. ZUPT gives little (horizontal 399.5 -> 379.0 m raw, 506.9 -> 486.0 m calibrated) because the only quiet candidate is at the end: the velocity error already reached 3.6-4.2 m/s before the reset. ZUPT stops integration there; it cannot repair drift accumulated while walking. No quiet period exists mid-route; a torso/hand-carried IMU has no zero-velocity instants during walking.
5. Heading: device yaw total change -32.9 deg disagrees with calibrated-gyro -1.2 deg by 31.7 deg. Unknown which is closer to the truth (route closure and equal start/end heading unconfirmed; device yaw may use magnetometer). Do not read -1.2 deg as a closure success.

## Anomalies / not resolved
- Absolute displacement (hundreds of metres) far exceeds any plausible route size; the trajectories are dominated by drift and are not usable as positions.
- A1 did not reduce horizontal residual acceleration in the end window.
- Initial velocity 0 unconfirmed; an initial velocity error dv0 adds dv0*T (0.05 m/s -> 8 m); not run.
- `e357d59` is not on this server; the fixes listed for 04 were re-implemented from the description and self-tested.

## Next steps (need your decision)
Confirm with the collector whether D2 starts/ends at rest and whether the route is closed (camera frames at 0-4 s and 157-163 s could show it). A two-window velocity de-drift between ZUPT blocks is a possible extra, but it would exploit the end-stop condition and is not applied.
