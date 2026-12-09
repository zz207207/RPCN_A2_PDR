# Before/after comparison: three motion models, raw and A1-calibrated (IMU only)

Scope: IMU acceleration, angular velocity, device time and the `/imu/data` orientation quaternion only. No video or image data is used. Rest detection uses the IMU alone and gives **rest candidates**, never confirmed facts. There is **no independent reference trajectory**: end distances are *estimated displacements*, not localisation errors; no ATE/RPE is reported; a smoother-looking path, a smaller end distance or a zero velocity enforced by a constraint is not evidence of accuracy. The route is not assumed closed, square, or to start and end with equal heading/height. 2D models keep their prescribed simplification (original version kept) and a corrected version is listed next to it. Initial velocity 0 and the fixed 1 m/s of 2D-CV are assumptions.

Units: metres, seconds, degrees; coordinates are gravity-aligned with the initial horizontal forward direction as X (initial heading 0). Start = circle, end = square. Plots of the same model share axes between before and after; extra zoom figures are separate.

## Versions (what changed, and what the inputs/assumptions are)
| ID | Model | Category | Definition | Input / assumption change vs original |
|---|---|---|---|---|
| CV0 | 2D-CV | original | psi += gz dt; speed 1 m/s | gyro z only |
| CV1 | 2D-CV | **corrected** | psi += (R omega)_z dt, R tracked by gyro integration from the initial tilt | all 3 gyro axes + initial tilt (start candidate accel mean; else first quaternion) |
| CVd | 2D-CV | aided (diagnostic) | heading from device quaternion yaw | uses the device orientation (internal fusion output, not truth) |
| CV2 | 2D-CV | constraint-assisted (hypothesis) | CV1 with speed 0 inside IMU rest candidates | assumes the candidates are real stops |
| ACC0 | 2D-ACC | original | body ax, ay rotated by psi(gz), no gravity or tilt handling | - |
| ACC1 | 2D-ACC | **corrected** | X/Y of a_w = R(q) f + g (device attitude per sample), integrated | needs the device quaternion; **same computation as INS_A, horizontal part** |
| ACCg | 2D-ACC | diagnostic | same with gyro-only attitude (= X/Y of INS1) | gyro-only attitude |
| INS0 | 3D-INS | original | gyro-only attitude, initial tilt from first quaternion | - |
| INS1 | 3D-INS | **corrected** | gyro-only, initial tilt from the start rest candidate (strict, else loose; else first quaternion) | initial-tilt rule |
| INS1g | 3D-INS | extra calibration (separate label) | INS1 minus the mean gyro of all strict IMU rest candidates of the record | estimated from this record's candidates, not A1; the A1 case is "A1 + residual" |
| INS_A | 3D-INS | aided | device attitude for every sample | uses the device quaternion |
| INS_Z | 3D-INS | constraint-assisted (hypothesis) | INS_A + zero-velocity reset in strict IMU rest candidates | assumes candidates are rest |
| INS_R | 3D-INS | constraint-assisted (hypothesis) | INS_A with a constant world-frame residual acceleration estimated from the end-candidate velocity (v=0 there, v(0)=0) | end velocity constraint is used by construction, so the zero end velocity is NOT a validation; the horizontal constant-residual assumption was contradicted earlier in D2 |
| INS0_T, INS_A_T | 3D-INS | time base | same as INS0 / INS_A with dt from `/imu/time_ref` (device clock) | device time |

A1 parameters (Group14 device) are applied unchanged to every record. Group4 is treated as the **same physical device** as Group14, as stated by the user; the bags themselves do not record model or serial number, so this is not verifiable from the data. The raw runs are kept next to the A1 runs.

## D2 (Group14, bag _202611301638.46; 16367 samples, 163.7 s)

### 2D-CV
| ID | version | calib | horiz. end [m] | vert. end [m] | heading change [deg] | median speed [m/s] | mean tilt diff to device [deg] |
|---|---|---|---|---|---|---|---|
| CV0 | original (body gz) | A1 | 11.34 | - | -0.19 | 1.0 | - |
| CV1 | tilt-aware heading | A1 | 11.11 | - | -2.15 | 1.0 | - |
| CVd | device quaternion yaw (attitude-aided) | A1 | 10.99 | - | -32.87 | 1.0 | - |
| CV2 | tilt-aware + stop at rest windows | A1 | 4.71 | - | -2.15 | 1.0 | - |
| CV0 | original (body gz) | raw | 10.19 | - | -27.1 | 1.0 | - |
| CV1 | tilt-aware heading | raw | 11.18 | - | -32.71 | 1.0 | - |
| CVd | device quaternion yaw (attitude-aided) | raw | 10.99 | - | -32.87 | 1.0 | - |
| CV2 | tilt-aware + stop at rest windows | raw | 8.43 | - | -32.71 | 1.0 | - |

<img src="D2/Fig01_2D-CV_trajectories.png" width="900">

<img src="D2/Fig02_2D-CV_heading.png" width="900">

### 2D-ACC
| ID | version | calib | horiz. end [m] | vert. end [m] | heading change [deg] | median speed [m/s] | mean tilt diff to device [deg] |
|---|---|---|---|---|---|---|---|
| ACC0 | original (body ax, ay) | A1 | 718.18 | - | -0.19 | 7.24 | - |
| ACC1 | tilt-compensated (device attitude, X/Y) | A1 | 506.91 | - | -32.87 | 3.92 | - |
| ACCg | tilt-compensated (gyro-only attitude, X/Y) | A1 | 1340.12 | - | -1.22 | 7.2 | - |
| ACC0 | original (body ax, ay) | raw | 527.99 | - | -27.1 | 5.88 | - |
| ACC1 | tilt-compensated (device attitude, X/Y) | raw | 399.53 | - | -32.87 | 2.73 | - |
| ACCg | tilt-compensated (gyro-only attitude, X/Y) | raw | 7135.39 | - | -27.53 | 25.96 | - |

<img src="D2/Fig03_2D-ACC_trajectories.png" width="900">

<img src="D2/Fig04_2D-ACC_trajectories_zoom.png" width="900">

<img src="D2/Fig05_2D-ACC_speed.png" width="900">

### 3D-INS (gyro-only versions)
| ID | version | calib | horiz. end [m] | vert. end [m] | heading change [deg] | median speed [m/s] | mean tilt diff to device [deg] |
|---|---|---|---|---|---|---|---|
| INS0 | original (gyro-only, first-quaternion tilt) | A1 | 2794.06 | 21.7 | -1.22 | 15.75 | 1.5 |
| INS1 | gyro-only, tilt from start rest candidate | A1 | 1340.12 | 1.18 | -1.22 | 7.2 | 0.87 |
| INS1g | INS1 + static-window gyro bias (extra calibration) | A1 | 4769.29 | 992.75 | 47.52 | 27.72 | 6.37 |
| INS0_T | INS0 with device-time dt | A1 | 2794.51 | 22.23 | -1.22 | 15.76 | - |
| INS0 | original (gyro-only, first-quaternion tilt) | raw | 8275.34 | 683.8 | -27.51 | 32.42 | 6.0 |
| INS1 | gyro-only, tilt from start rest candidate | raw | 7135.39 | 616.63 | -27.53 | 26.03 | 5.7 |
| INS1g | INS1 + static-window gyro bias (extra calibration) | raw | 4649.07 | 819.21 | 47.5 | 28.24 | 6.39 |
| INS0_T | INS0 with device-time dt | raw | 8275.78 | 684.37 | -27.51 | 32.42 | - |

<img src="D2/Fig06_3D-INS_trajectories.png" width="900">

<img src="D2/Fig07_3D-INS_speed.png" width="900">

<img src="D2/Fig08_3D-INS_heading.png" width="900">

<img src="D2/Fig09_3D-INS_vertical_position.png" width="900">

### Layered comparison: aided, ZUPT, retrospective
| ID | version | calib | horiz. end [m] | vert. end [m] | heading change [deg] | median speed [m/s] | mean tilt diff to device [deg] |
|---|---|---|---|---|---|---|---|
| INS_A | device attitude (aided) | A1 | 506.91 | 4.66 | -32.87 | 3.92 | - |
| INS_A_T | INS_A with device-time dt | A1 | 505.98 | 4.13 | -32.87 | 3.92 | - |
| INS_Z | device attitude + ZUPT | A1 | 486.02 | 4.17 | -32.87 | 3.92 | - |
| INS_R | device attitude + retrospective constant residual | A1 | 266.71 | 1.25 | -32.87 | 1.92 | - |
| INS_A | device attitude (aided) | raw | 399.53 | 158.68 | -32.87 | 2.94 | - |
| INS_A_T | INS_A with device-time dt | raw | 398.53 | 158.16 | -32.87 | 2.94 | - |
| INS_Z | device attitude + ZUPT | raw | 379.05 | 145.2 | -32.87 | 2.94 | - |
| INS_R | device attitude + retrospective constant residual | raw | 221.27 | 4.92 | -32.87 | 1.78 | - |

<img src="D2/Fig10_layers_trajectories.png" width="900">

<img src="D2/Fig11_layers_speed.png" width="900">

### Diagnostics
<img src="D2/Fig12_attitude_consistency.png" width="900">

<img src="D2/Fig13_sensitivity.png" width="900">

**IMU rest candidates** (`results/D2/windows.csv`)

| record | rule | start_s | end_s | duration_s | position |
|---|---|---|---|---|---|
| D2 | strict rule: rest candidates (ZUPT / end constraint / residual checks) | 156.77 | 163.16 | 6.39 | end |
| D2 | loose rule: start-of-record candidate (initial tilt) | 0.5 | 4.25 | 3.75 | start |
| D2 | loose rule: start-of-record candidate (initial tilt) | 155.63 | 163.16 | 7.53 | end |

**Initial tilt** (`results/D2/init_tilt.csv`)

| record | calibration | initial tilt source | roll_quat_deg | pitch_quat_deg | roll_used_deg | pitch_used_deg | tilt_difference_deg |
|---|---|---|---|---|---|---|---|
| D2 | raw | loose start candidate mean specific force (0.5-4.2 s, 375 samples) | -3.264 | 1.466 | -3.993 | 1.504 | 0.73 |
| D2 | A1 | loose start candidate mean specific force (0.5-4.2 s, 375 samples) | -3.264 | 1.466 | -4.319 | 1.357 | 1.061 |

**Residuals in the candidates (gyro mean after calibration, accel residual R(q)f+g, quaternion-vs-accel tilt)** (`results/D2/rest_window_residuals.csv`)

| record | calibration | window | start_s | end_s | gyro_mean_x | gyro_mean_y | gyro_mean_z | gyro_mean_norm_rads | accel_residual_x | accel_residual_y | accel_residual_z | accel_residual_horizontal | quat_vs_accel_tilt_deg |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| D2 | raw | start | 0.5 | 4.25 | -0.0021 | -0.0035 | 0.0002 | 0.004 | -0.0236 | 0.0754 | 0.0112 | 0.079 | 1.79 |
| D2 | raw | end | 156.77 | 163.16 | -0.0101 | 0.0044 | -0.008 | 0.0136 | 0.0525 | -0.0431 | 0.0115 | 0.0679 | 0.919 |
| D2 | A1 | start | 0.5 | 4.25 | 0.003 | -0.0031 | 0.0031 | 0.0052 | 0.0011 | 0.0193 | 0.0019 | 0.0194 | 1.723 |
| D2 | A1 | end | 156.77 | 163.16 | -0.0051 | 0.0048 | -0.0051 | 0.0087 | 0.0428 | -0.1032 | 0.0003 | 0.1117 | 1.05 |

**Gyro mean in the candidates** (`results/D2/gyro_residual_bias.csv`)

| record | calibration | window | start_s | end_s | gyro_mean_x | gyro_mean_y | gyro_mean_z |
|---|---|---|---|---|---|---|---|
| D2 | raw | start | 0.5 | 4.25 | -0.0021 | -0.0035 | 0.0002 |
| D2 | raw | end | 156.77 | 163.16 | -0.0101 | 0.0044 | -0.008 |
| D2 | raw | used for INS1g (all strict rest windows) | nan | nan | -0.0101 | 0.0044 | -0.008 |
| D2 | A1 | start | 0.5 | 4.25 | 0.003 | -0.0031 | 0.0031 |
| D2 | A1 | end | 156.77 | 163.16 | -0.0051 | 0.0048 | -0.0051 |
| D2 | A1 | used for INS1g (all strict rest windows) | nan | nan | -0.0051 | 0.0048 | -0.0051 |

**Time base** (`results/D2/time_base.csv`)

| record | time base | dt_mean_ms | dt_std_ms | dt_min_ms | dt_max_ms | total_s |
|---|---|---|---|---|---|---|
| D2 | host header | 9.9998 | 0.4888 | 4.2763 | 15.2634 | 163.6569 |
| D2 | device /imu/time_ref (1 fallback interval) | 10.0 | 0.0 | 10.0 | 10.0 | 163.66 |

## A1 on Group4: how it was applied and what the data show
Group4 is treated as the **same physical device** as Group14 (stated by the user); the bags do not record model or serial number, so this cannot be verified from the data. A1 (ba, sa, bg, sg = 0) is applied unchanged to all four records, with no re-estimation. Effect of A1 per record:

| record | gyro-only tilt diff to device (mean) raw -> A1 [deg] | INS1 horizontal end raw -> A1 [m] | INS_A vertical end raw -> A1 [m] | INS_A horizontal end raw -> A1 [m] | CV1 heading change raw -> A1 [deg] | A1 gyro mean in the end candidate [rad/s] |
|---|---|---|---|---|---|---|
| D2 | 5.7 -> 0.9 | 7135 -> 1340 | 158.7 -> 4.7 | 400 -> 507 | -32.7 -> -2.1 | (-0.0051, 0.0048, -0.0051) |
| G4_1613 | 6.0 -> 1.5 | 6496 -> 835 | 159.6 -> 321.6 | 4476 -> 4593 | -26.1 -> 4.5 | (0.0001, 0.0024, 0.0097) |
| G4_1616 | 5.3 -> 0.8 | 5078 -> 1699 | 187.0 -> 38.3 | 102 -> 191 | -25.6 -> 3.9 | (0.0000, -0.0082, 0.0175) |
| G4_1620 | 5.9 -> 0.8 | 7092 -> 1825 | 183.2 -> 6.0 | 333 -> 447 | -24.0 -> 7.7 | (-0.0037, -0.0044, 0.0217) |

- Consistent across all four records: A1 brings the gyro-only attitude closer to the device attitude (mean tilt difference 5.3-6.0 deg -> 0.8-1.5 deg), lowers the gyro-only 3D end displacement 3-8 times, and shifts the gyro heading change by +30 to +32 deg (raw -24 to -33 deg -> -2 to +8 deg), about the size expected from bg_z = -0.0029 rad/s over 165-174 s (27 deg). This supports the A1 gyro bias being appropriate for these records. It is consistency with another sensor output (the device attitude), not proof against ground truth.
- Vertical: A1 removes the z bias in D2 (158.7 -> 4.7 m), G4_1616 (187.0 -> 38.3 m) and G4_1620 (183.2 -> 6.0 m); in G4_1613 the vertical result got larger (159.6 -> 321.6 m) because that record starts with a wrong device quaternion tilt (see C).
- Horizontal: A1 does not reduce the horizontal end displacement of the device-attitude version (D2 400 -> 507, G4_1616 102 -> 191, G4_1620 333 -> 447, G4_1613 4476 -> 4593 m).
- Not resolved: the A1 gyro mean in the Group4 end candidates stays +0.010 to +0.022 rad/s in z (D2: -0.005), so either those end candidates are not at rest or the gyro z bias differs somewhat between sessions.

## Group4 (SURFdrive `group 4`, 3 bags; A1 applied, treated as the same device)

Same code, same rules (thresholds not re-tuned). Both raw and A1-calibrated runs are shown.

### G4_1613

IMU rest candidates (strict rule):

| start_s | end_s | duration_s | position |
|---|---|---|---|
| 0.5 | 7.33 | 6.83 | start |
| 165.94 | 171.12 | 5.18 | end |

| ID | version | calib | horiz. end [m] | vert. end [m] | heading change [deg] | median speed [m/s] | mean tilt diff to device [deg] |
|---|---|---|---|---|---|---|---|
| CV0 | original (body gz) | A1 | 14.88 | - | 3.43 | 1.0 | - |
| CV1 | tilt-aware heading | A1 | 15.01 | - | 4.54 | 1.0 | - |
| CVd | device quaternion yaw (attitude-aided) | A1 | 12.5 | - | -48.68 | 1.0 | - |
| CV2 | tilt-aware + stop at rest windows | A1 | 3.0 | - | 4.54 | 1.0 | - |
| ACC0 | original (body ax, ay) | A1 | 2550.69 | - | 3.43 | 17.01 | - |
| ACC1 | tilt-compensated (device attitude, X/Y) | A1 | 4592.57 | - | -48.68 | 28.33 | - |
| INS0 | original (gyro-only, first-quaternion tilt) | A1 | 37716.48 | 4989.83 | 4.12 | 222.32 | 14.25 |
| INS1 | gyro-only, tilt from start rest candidate | A1 | 835.43 | 16.12 | 4.05 | 3.93 | 1.54 |
| INS1g | INS1 + static-window gyro bias (extra calibration) | A1 | 2952.76 | 60.79 | -59.73 | 11.49 | 2.95 |
| INS_A | device attitude (aided) | A1 | 4592.57 | 321.62 | -48.68 | 28.39 | - |
| INS_Z | device attitude + ZUPT | A1 | 2290.47 | 83.4 | -48.68 | 15.2 | - |
| INS_R | device attitude + retrospective constant residual | A1 | 2203.19 | 166.08 | -48.68 | 15.01 | - |
| CV0 | original (body gz) | raw | 11.7 | - | -24.79 | 1.0 | - |
| CV1 | tilt-aware heading | raw | 10.92 | - | -26.12 | 1.0 | - |
| CVd | device quaternion yaw (attitude-aided) | raw | 12.5 | - | -48.68 | 1.0 | - |
| CV2 | tilt-aware + stop at rest windows | raw | 9.28 | - | -26.12 | 1.0 | - |
| ACC0 | original (body ax, ay) | raw | 2560.05 | - | -24.79 | 17.67 | - |
| ACC1 | tilt-compensated (device attitude, X/Y) | raw | 4475.86 | - | -48.68 | 27.41 | - |
| INS0 | original (gyro-only, first-quaternion tilt) | raw | 31353.02 | 3939.8 | -24.27 | 200.74 | 12.12 |
| INS1 | gyro-only, tilt from start rest candidate | raw | 6495.63 | 632.08 | -23.2 | 21.45 | 6.0 |
| INS1g | INS1 + static-window gyro bias (extra calibration) | raw | 3815.63 | 78.18 | -59.71 | 17.44 | 3.18 |
| INS_A | device attitude (aided) | raw | 4475.86 | 159.58 | -48.68 | 27.43 | - |
| INS_Z | device attitude + ZUPT | raw | 2149.73 | 51.63 | -48.68 | 14.1 | - |
| INS_R | device attitude + retrospective constant residual | raw | 2036.23 | 172.2 | -48.68 | 13.03 | - |

<img src="G4_1613/Fig01_2D-CV_trajectories.png" width="700">
<img src="G4_1613/Fig03_2D-ACC_trajectories.png" width="700">
<img src="G4_1613/Fig06_3D-INS_trajectories.png" width="700">
<img src="G4_1613/Fig10_layers_trajectories.png" width="700">
<img src="G4_1613/Fig12_attitude_consistency.png" width="700">


### G4_1616

IMU rest candidates (strict rule):

| start_s | end_s | duration_s | position |
|---|---|---|---|
| 0.5 | 4.16 | 3.66 | start |
| 162.7 | 164.83 | 2.13 | end |

| ID | version | calib | horiz. end [m] | vert. end [m] | heading change [deg] | median speed [m/s] | mean tilt diff to device [deg] |
|---|---|---|---|---|---|---|---|
| CV0 | original (body gz) | A1 | 14.25 | - | 2.96 | 1.0 | - |
| CV1 | tilt-aware heading | A1 | 14.79 | - | 3.88 | 1.0 | - |
| CVd | device quaternion yaw (attitude-aided) | A1 | 12.56 | - | -18.37 | 1.0 | - |
| CV2 | tilt-aware + stop at rest windows | A1 | 9.04 | - | 3.88 | 1.0 | - |
| ACC0 | original (body ax, ay) | A1 | 3057.31 | - | 2.96 | 22.44 | - |
| ACC1 | tilt-compensated (device attitude, X/Y) | A1 | 190.91 | - | -18.37 | 1.46 | - |
| INS0 | original (gyro-only, first-quaternion tilt) | A1 | 2835.79 | 6.84 | 3.77 | 17.87 | 1.24 |
| INS1 | gyro-only, tilt from start rest candidate | A1 | 1698.96 | 26.05 | 3.77 | 11.27 | 0.8 |
| INS1g | INS1 + static-window gyro bias (extra calibration) | A1 | 707.92 | 20.78 | -65.52 | 6.2 | 1.1 |
| INS_A | device attitude (aided) | A1 | 190.91 | 38.27 | -18.37 | 1.47 | - |
| INS_Z | device attitude + ZUPT | A1 | 157.04 | 33.81 | -18.37 | 1.37 | - |
| INS_R | device attitude + retrospective constant residual | A1 | 233.35 | 10.82 | -18.37 | 1.54 | - |
| CV0 | original (body gz) | raw | 11.82 | - | -24.23 | 1.0 | - |
| CV1 | tilt-aware heading | raw | 11.37 | - | -25.64 | 1.0 | - |
| CVd | device quaternion yaw (attitude-aided) | raw | 12.56 | - | -18.37 | 1.0 | - |
| CV2 | tilt-aware + stop at rest windows | raw | 9.62 | - | -25.64 | 1.0 | - |
| ACC0 | original (body ax, ay) | raw | 3031.18 | - | -24.23 | 23.59 | - |
| ACC1 | tilt-compensated (device attitude, X/Y) | raw | 102.47 | - | -18.37 | 1.03 | - |
| INS0 | original (gyro-only, first-quaternion tilt) | raw | 4051.36 | 460.43 | -21.81 | 22.78 | 5.2 |
| INS1 | gyro-only, tilt from start rest candidate | raw | 5078.14 | 495.51 | -21.8 | 20.28 | 5.3 |
| INS1g | INS1 + static-window gyro bias (extra calibration) | raw | 1374.33 | 165.59 | -65.51 | 9.13 | 1.29 |
| INS_A | device attitude (aided) | raw | 102.47 | 187.04 | -18.37 | 1.78 | - |
| INS_Z | device attitude + ZUPT | raw | 86.24 | 170.74 | -18.37 | 1.76 | - |
| INS_R | device attitude + retrospective constant residual | raw | 80.1 | 3.32 | -18.37 | 1.0 | - |

<img src="G4_1616/Fig01_2D-CV_trajectories.png" width="700">
<img src="G4_1616/Fig03_2D-ACC_trajectories.png" width="700">
<img src="G4_1616/Fig06_3D-INS_trajectories.png" width="700">
<img src="G4_1616/Fig10_layers_trajectories.png" width="700">
<img src="G4_1616/Fig12_attitude_consistency.png" width="700">


### G4_1620

IMU rest candidates (strict rule):

| start_s | end_s | duration_s | position |
|---|---|---|---|
| 0.5 | 3.63 | 3.13 | start |
| 171.74 | 173.24 | 1.5 | end |

| ID | version | calib | horiz. end [m] | vert. end [m] | heading change [deg] | median speed [m/s] | mean tilt diff to device [deg] |
|---|---|---|---|---|---|---|---|
| CV0 | original (body gz) | A1 | 12.56 | - | 7.51 | 1.0 | - |
| CV1 | tilt-aware heading | A1 | 12.71 | - | 7.68 | 1.0 | - |
| CVd | device quaternion yaw (attitude-aided) | A1 | 12.9 | - | -10.29 | 1.0 | - |
| CV2 | tilt-aware + stop at rest windows | A1 | 8.19 | - | 7.68 | 1.0 | - |
| ACC0 | original (body ax, ay) | A1 | 3056.35 | - | 7.51 | 22.13 | - |
| ACC1 | tilt-compensated (device attitude, X/Y) | A1 | 446.95 | - | -10.29 | 3.64 | - |
| INS0 | original (gyro-only, first-quaternion tilt) | A1 | 5762.44 | 106.26 | 7.63 | 31.68 | 2.33 |
| INS1 | gyro-only, tilt from start rest candidate | A1 | 1825.14 | 5.36 | 7.5 | 12.62 | 0.78 |
| INS1g | INS1 + static-window gyro bias (extra calibration) | A1 | 7409.77 | 821.43 | -58.05 | 24.57 | 5.78 |
| INS_A | device attitude (aided) | A1 | 446.95 | 6.0 | -10.29 | 3.64 | - |
| INS_Z | device attitude + ZUPT | A1 | 433.06 | 7.6 | -10.29 | 3.44 | - |
| INS_R | device attitude + retrospective constant residual | A1 | 282.17 | 2.77 | -10.29 | 1.79 | - |
| CV0 | original (body gz) | raw | 11.38 | - | -21.06 | 1.0 | - |
| CV1 | tilt-aware heading | raw | 11.95 | - | -23.99 | 1.0 | - |
| CVd | device quaternion yaw (attitude-aided) | raw | 12.9 | - | -10.29 | 1.0 | - |
| CV2 | tilt-aware + stop at rest windows | raw | 11.6 | - | -23.99 | 1.0 | - |
| ACC0 | original (body ax, ay) | raw | 3029.55 | - | -21.06 | 20.73 | - |
| ACC1 | tilt-compensated (device attitude, X/Y) | raw | 332.93 | - | -10.29 | 2.02 | - |
| INS0 | original (gyro-only, first-quaternion tilt) | raw | 6322.72 | 686.13 | -19.76 | 22.12 | 6.3 |
| INS1 | gyro-only, tilt from start rest candidate | raw | 7092.2 | 721.14 | -19.89 | 28.64 | 5.89 |
| INS1g | INS1 + static-window gyro bias (extra calibration) | raw | 7835.29 | 659.53 | -58.03 | 27.71 | 5.81 |
| INS_A | device attitude (aided) | raw | 332.93 | 183.18 | -10.29 | 2.21 | - |
| INS_Z | device attitude + ZUPT | raw | 285.46 | 173.18 | -10.29 | 2.19 | - |
| INS_R | device attitude + retrospective constant residual | raw | 145.92 | 14.87 | -10.29 | 1.42 | - |

<img src="G4_1620/Fig01_2D-CV_trajectories.png" width="700">
<img src="G4_1620/Fig03_2D-ACC_trajectories.png" width="700">
<img src="G4_1620/Fig06_3D-INS_trajectories.png" width="700">
<img src="G4_1620/Fig10_layers_trajectories.png" width="700">
<img src="G4_1620/Fig12_attitude_consistency.png" width="700">



## Cross-record summary (estimated displacements; before -> after)
| record | calib | 2D-CV heading change CV0 -> CV1 [deg] | 2D-ACC horizontal end ACC0 -> ACC1 [m] | 3D end INS0 -> INS1 -> INS_A [m] | INS_A -> +ZUPT [m] | INS_R [m] | mean tilt diff to device INS0 / INS1 / INS1g [deg] | vertical end INS0 / INS_A [m] |
|---|---|---|---|---|---|---|---|---|
| D2 | raw | -27.1 -> -32.7 | 528 -> 400 | 8275 -> 7135 -> 400 | 400 -> 379 | 221 | 6.0 / 5.7 / 6.4 | 684 / 159 |
| D2 | A1 | -0.2 -> -2.1 | 718 -> 507 | 2794 -> 1340 -> 507 | 507 -> 486 | 267 | 1.5 / 0.9 / 6.4 | 22 / 5 |
| G4_1613 | raw | -24.8 -> -26.1 | 2560 -> 4476 | 31353 -> 6496 -> 4476 | 4476 -> 2150 | 2036 | 12.1 / 6.0 / 3.2 | 3940 / 160 |
| G4_1616 | raw | -24.2 -> -25.6 | 3031 -> 102 | 4051 -> 5078 -> 102 | 102 -> 86 | 80 | 5.2 / 5.3 / 1.3 | 460 / 187 |
| G4_1620 | raw | -21.1 -> -24.0 | 3030 -> 333 | 6323 -> 7092 -> 333 | 333 -> 285 | 146 | 6.3 / 5.9 / 5.8 | 686 / 183 |

Same rules and thresholds for every record (no re-tuning): IMU-only rest candidates (strict: std|a| < 0.20 m/s^2, mean|omega| < 0.08 rad/s, |mean|a| - g| < 0.30, >= 2 s, 0.5 s margins; loose: 0.30 / 0.12), initial tilt from the strict start candidate (else loose, else first quaternion).

## What was fixed, what remains (A-D)
**A. Implementation errors / shortcomings fixed**
- 2D-CV used the body-z rate as heading rate. For a rigid rotation about the vertical with the device tilted by 25 deg this under-reports the turn (1.359 vs 1.500 rad in the test) and fails at 85 deg pitch (0.129 rad); the tilt-aware update (R omega)_z is exact in all tested tilts. Heading change CV0 -> CV1: D2 -27.1 -> -32.7 (raw), -0.2 -> -2.1 (A1); G4_1613 -24.8 -> -26.1 and 3.4 -> 4.5; G4_1616 -24.2 -> -25.6 and 3.0 -> 3.9; G4_1620 -21.1 -> -24.0 and 7.5 -> 7.7 deg. The shift has the same sign in all eight pairs. The end distance of the 2D-CV paths hardly changes (10-15 m, fixed 1 m/s).
- 2D-ACC used body ax, ay as horizontal acceleration including the gravity component of a tilted device: a pure 10/-5 deg tilt at rest gives 214 m of false displacement in 15 s (test). The tilt-compensated version removes it: raw D2 528 -> 400, G4_1616 3031 -> 102, G4_1620 3030 -> 333 m; A1 D2 718 -> 507, G4_1616 3057 -> 191, G4_1620 3056 -> 447 m; G4_1613 gets worse (2560 -> 4476 raw, 2551 -> 4593 A1 m, see C).
- Design error found and fixed: the first static-window gyro bias used the loose start candidate (mean gyro 0.017 rad/s in D2 = not at rest); now only strict candidates are used.
- Time base: header-time dt (4.2-15.5 ms) is host receive jitter; `/imu/time_ref` (device clock) is exactly 10.000 ms per step with no gaps, wraps or duplicates, matched to IMU samples by identical header stamp (G4_1613: sample i+1; others: sample i; at most one sample without device time, filled with the median step). Device time changes the end displacement by <= 2 m in every record and version tested: not a significant error source.

**B. Model-assumption problems handled**
- Initial tilt from the start candidate instead of the first quaternion (INS1). With A1: D2 2794 -> 1340 m (z 21.7 -> 1.2), G4_1613 37717 -> 835, G4_1616 2836 -> 1699, G4_1620 5762 -> 1825 m. The angle change is small in D2/G4_1616 (0.4-1.1 deg) and large in G4_1613 (14.8 deg); the result is sensitive because gyro-only 3D integration amplifies tilt. Raw and A1 runs use the same rule on their own accelerations (not a common initial attitude; they differ by 0.3 deg in D2).
- Initial velocity zero: +-0.1 m/s changes the D2 device-attitude end distance by <= 16 m (`results/D2/sensitivity.csv`); not the main drift source; the zero is still an assumption.
- Static-window gyro bias (INS1g, extra, separate from A1): with raw data it helps the tilt consistency in G4_1613 and G4_1616 only; on top of A1 it is worse in every record (mean tilt difference 6.4 / 3.0 / 1.1 / 5.8 deg vs 0.9 / 1.5 / 0.8 / 0.8 deg with A1 alone). Not adopted; the short rest candidates do not give a reliable bias.
- ZUPT and retrospective constant residual (IMU-only candidates, hypothesis-assisted): with A1, ZUPT D2 507 -> 486, G4_1613 4593 -> 2291, G4_1616 191 -> 157, G4_1620 447 -> 433 m; the G4_1613 change comes from the long start candidate stopping the false acceleration of the wrong initial tilt. Retrospective with A1: 267, 2203, 233, 282 m (worse than the unconstrained 191 m in G4_1616). The end velocity is forced to zero, so this is not a validation, and the horizontal constant-residual assumption was contradicted by D2 rest residuals.

**C. Remaining limits with experimental support**
- Gyro-only 3D with A1 still ends 835-1825 m from the start (mean tilt difference to the device attitude 0.8-1.5 deg; 0.5 b T^2 of a 0.1 m/s^2 error over 170 s is 1400 m). With the device attitude: 191-507 m (G4_1613: 4593 m).
- Horizontal residual specific force in the rest candidates after A1 is 0.019-0.137 m/s^2 (excluding the G4_1613 start candidate, 1.86), different in start and end candidates.
- G4_1613 starts with a device quaternion inconsistent with the measured gravity (10.9 deg in the start candidate, about 20 s to recover): every device-attitude version of this record inherits that tilt error (INS_A 4593 m vs 191 and 447 m).
- Median speeds are implausible for walking in several versions (D2 INS_A with A1 3.9 m/s, G4_1620 3.6 m/s); G4_1616 with A1 gives 1.5 m/s. Plausibility is not a proof.
- Rest candidates: 1.5-6.4 s long at the end; thresholds change them (`rest_window_sensitivity.csv`).

**D. Not verified (guesses)**
- That Group4 is the Group14 device (user statement) and that A1 parameters stay valid across sessions (the end-candidate gyro z after A1 is +0.010 to +0.022 rad/s in Group4).
- Cause of the velocity-error build-up during walking; whether the rest candidates are at zero velocity; whether each record starts at rest; whether the G4_1613 quaternion had not converged.
- Device yaw as a heading reference: total change D2 -32.9, G4_1613 -48.7, G4_1616 -18.4, G4_1620 -10.3 deg versus -2.1/+4.5/+3.9/+7.7 deg from the A1 gyro; in D2 it matches the raw gyro only by coincidence (raw integral with device tilt: -28.4 deg) and drifts opposite to the raw gyro in the end candidate. No independent heading reference exists.
- Route closure, equal start/end heading and height: not assumed, not known.

## Tests (production functions; non-zero exit code on failure)
`python scripts/test_imucore.py` -> 35 of 35 pass (`results/test_results.csv`): static, tilted static, constant velocity/acceleration with irregular dt, tilted known rotations (25/20/85 deg), three-axis known angular velocity, circle, stop-go, ZUPT, bias estimation, calibration formula, device-time matching and error cases, IMU-only rest candidates (end, middle, none), and regression of CV0/ACC0/INS0 against the earlier baseline trajectories E1/E3/E5 (max difference < 1e-6 m).

## Reproduce
```bash
python scripts/01_prepare_records.py         # per-record CSVs (exported from the bags with 00_extract_in_docker.py)
python scripts/test_imucore.py               # tests, exit code != 0 on failure
for r in D2 G4_1613 G4_1616 G4_1620; do python scripts/run_record.py $r; done
python scripts/make_comparison.py && python scripts/finalize_readme.py
```
Files: `results/<record>/metrics.csv` (all versions), `traj/` (10 Hz trajectories), `windows.csv`, `init_tilt.csv`, `rest_window_residuals.csv`, `gyro_residual_bias.csv`, `sensitivity.csv`, `time_base.csv`, `tilt_difference_timeseries.csv`; `results/comparison/overview_table.csv` (all records and versions); figures `results/comparison/<record>/Fig01-Fig13`. The earlier deliverables (`experiments/`, `experiments_extension/`) are the "before" records and are unchanged.
