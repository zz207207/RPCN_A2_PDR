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

A1 parameters are applied to D2 (the Group14 device) only. For Group4 the device identity is not recorded, so A1 is not applied and only raw runs exist ("A1-calibrated: not applicable").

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

## Applicability of the A1 parameters to Group4 (checked, not assumed)
The device identity (model/serial) of Group4 is not recorded in the bags, so "same device" cannot be established. Rest-candidate means of the raw signals, against the A1 values (bg = [-0.00503, -0.00037, -0.00287] rad/s, ba_z = +0.0125 m/s^2):

| record | window | time [s] | raw gyro mean x [rad/s] | y | z | raw accel z residual R(q)f+g [m/s^2] |
|---|---|---|---|---|---|---|
| D2 | start | 0.5-4.2 | -0.0021 | -0.0035 | 0.0002 | 0.0112 |
| D2 | end | 156.8-163.2 | -0.0101 | 0.0044 | -0.0080 | 0.0115 |
| G4_1613 | start | 0.5-7.3 | -0.0041 | -0.0011 | 0.0012 | -0.1673 |
| G4_1613 | end | 165.9-171.1 | -0.0049 | 0.0020 | 0.0069 | 0.0158 |
| G4_1616 | start | 0.5-4.2 | -0.0044 | 0.0036 | -0.0015 | 0.0153 |
| G4_1616 | end | 162.7-164.8 | -0.0050 | -0.0086 | 0.0147 | 0.0142 |
| G4_1620 | start | 0.5-3.6 | -0.0112 | 0.0026 | -0.0036 | 0.0104 |
| G4_1620 | end | 171.7-173.2 | -0.0087 | -0.0047 | 0.0188 | 0.0105 |

- Accelerometer z: the raw residual after gravity compensation is +0.010 to +0.016 m/s^2 in every candidate of D2 and Group4, in line with A1's ba_z = +0.0125. This is consistent with a similar z bias but does not prove the same device.
- Gyroscope: in the Group4 end candidates the raw z mean is +0.007 to +0.019 rad/s, opposite in sign to A1's bg_z = -0.0029, and the x/y values do not match A1 either; in D2 the raw end candidate (-0.010, +0.004, -0.008) is of the same order as A1's bg. The Group4 gyro evidence does not support A1.
- Decision: **A1 is not applied to Group4**; only raw runs exist (A1-calibrated = not applicable). The static-window gyro bias (INS1g) is the only calibration-like version there, estimated from each record's own rest candidates.

## Group4 (SURFdrive `group 4`, 3 bags; A1 not applied, raw only)

Same code, same rules (thresholds not re-tuned). Device identity of Group4 is not recorded, so A1 is not applied; the extra static-window gyro bias (INS1g) is the only calibration-like version.

### G4_1613

IMU rest candidates (strict rule):

| start_s | end_s | duration_s | position |
|---|---|---|---|
| 0.5 | 7.33 | 6.83 | start |
| 165.94 | 171.12 | 5.18 | end |

| ID | version | calib | horiz. end [m] | vert. end [m] | heading change [deg] | median speed [m/s] | mean tilt diff to device [deg] |
|---|---|---|---|---|---|---|---|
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
- 2D-CV used the body-z rate as heading rate. For a rigid rotation about the vertical with the device tilted by 25 deg this under-reports the turn (1.359 vs 1.500 rad in the test) and fails at 85 deg pitch (0.129 rad); the tilt-aware update (R omega)_z is exact in all tested tilts (test file below). Effect on D2: total heading change -27.1 -> -32.7 deg (raw), -0.2 -> -2.1 deg (A1); Group4: -24.8 -> -26.1, -24.2 -> -25.6, -21.1 -> -24.0 deg. The same-sign shift in all four records shows the tilt effect is real; the end distance of the 2D-CV paths hardly changes (10-13 m, fixed 1 m/s).
- 2D-ACC used body ax, ay as horizontal acceleration, including the gravity component of a tilted device: a pure 10/-5 deg tilt at rest gives 214 m of false displacement in 15 s (test). The tilt-compensated version (X/Y of the device-attitude integration) removes it: D2 528 -> 400 m (raw), 718 -> 507 m (A1); Group4: 3031 -> 102 m, 3030 -> 333 m, but 2560 -> 4476 m for G4_1613 (see C).
- A design error found in this round and fixed: the first version of the static-window gyro bias used the loose start candidate, whose mean gyro (0.017 rad/s in D2) shows it is not at rest; now only strict candidates are used.
- Time base: header-time dt (4.2-15.5 ms jitter) is host receive jitter; `/imu/time_ref` (device clock) is exactly 10.000 ms per step with no gaps, wraps or duplicates, matched to IMU samples by identical header stamp (D2/G4_1616/G4_1620: sample i; G4_1613: sample i+1; at most one sample without device time, filled with the median device step). Using the device time changes the end displacement by <= 2 m (e.g. INS0 8275.3 -> 8275.8 m; INS_A 399.5 -> 398.5 m): not a significant error source.

**B. Model-assumption problems handled**
- Initial tilt: the first-quaternion tilt was replaced by the start-candidate accelerometer mean (INS1). The change is small in angle (0.4-1.1 deg in D2 and G4_1616) but large in result because gyro-only 3D integration amplifies tilt: D2 A1 2794 -> 1340 m, z 21.7 -> 1.2 m; for G4_1613 the first quaternion is 14.8 deg off the measured gravity direction and 31353 -> 6496 m. Raw/A1 runs of a record use the same rule on their own accelerations (not a common initial attitude; the two differ by 0.3 deg in D2).
- Initial velocity zero: sensitivity +-0.1 m/s changes the D2 device-attitude end distance by <= 16 m (`results/D2/sensitivity.csv`). Not the main drift source; the zero itself is still an assumption.
- Static-window gyro bias (INS1g, extra calibration, separate from A1): improves the gyro-only tilt consistency with the device attitude in G4_1613 (6.0 -> 3.2 deg mean) and G4_1616 (5.3 -> 1.3), not in G4_1620 (5.9 -> 5.8) and not in D2 (A1: 0.9 -> 6.4; raw 5.7 -> 6.4); end displacements move in both directions. Not adopted as a correction.
- ZUPT and retrospective constant residual are hypothesis-assisted experiments from IMU-only rest candidates. ZUPT changes the end distance by 4-5% in D2 (400 -> 379 m, 507 -> 486 m) and by 15-17% in G4_1616/G4_1620 (102 -> 86, 333 -> 285 m), because the candidates are at the start/end only; in G4_1613 it halves it (4476 -> 2150 m) because the 7 s start candidate stops the false acceleration created by the wrong initial quaternion tilt, not because the drift of the walk is corrected. The retrospective version lowers D2 to 221 m (raw) and 267 m (A1) and Group4 to 80, 146, 2036 m, but the zero end velocity is forced, and the horizontal constant-residual assumption was contradicted earlier by D2 rest residuals (start vs end directions differ). Not a validation.

**C. Remaining limits with experimental support**
- Gyro-only 3D attitude differs from the device attitude by 0.9-6.3 deg on average (D2 raw 5.7-6.0, A1 0.9-1.5; Group4 INS1 5.3-6.0; INS0 of G4_1613 12.1) and produces end displacements of 1.3-31 km; with the device attitude the displacements are 100-500 m (G4_1613: 4476 m).
- Device-attitude integration still ends 100-500 m from the start. Horizontal residual specific force in the rest candidates is 0.007-0.13 m/s^2 excluding the G4_1613 start candidate (0.5 b T^2 over 165 s: 90-1800 m), different in start and end candidates; the velocity error builds up during walking rather than as a ramp (D2, earlier round).
- Vertical: the raw z residual (+0.010 to +0.016 m/s^2) gives 159-187 m vertical displacement of the device-attitude version in every raw record; A1 removes it in D2 (158.7 -> 4.7 m); Group4 has no verified calibration (A1 not applied).
- G4_1613: the device quaternion is inconsistent with the measured gravity for about 20 s at the start (10.9 deg in the start candidate), so every device-attitude version of this record inherits an initial tilt error (INS_A 4476 m vs 102 m / 333 m for the other two).
- Rest candidates: 1.5-6.4 s long at the end (G4_1620 1.5 s, D2 6.4 s); window thresholds change them (`rest_window_sensitivity.csv`).

**D. Not verified (guesses)**
- Cause of the velocity-error build-up during walking (dynamic-acceleration effects on the device attitude, step-induced rectification, sensor sample timing) was not tested.
- Whether the rest candidates are really at zero velocity; whether the start of each record is at rest.
- Whether the Group4 IMU is the Group14 unit; whether the device quaternion of G4_1613 had not converged (cause of the 10.9 deg mismatch).
- Device yaw as a heading reference: in D2 its total change (-32.9 deg) differs from the A1-calibrated gyro (-2.1 deg) by 31 deg and matches the raw gyro only by coincidence (the raw gyro integral with the device tilt gives -28.4 deg); in the D2 end candidate the device yaw drifts opposite to the raw gyro z. No independent heading reference exists.
- Route closure, equal start/end heading and height: not assumed, not known.

## Tests (production functions; non-zero exit code on failure)
`python scripts/test_imucore.py` -> 35 of 35 pass (`results/test_results.csv`): static, tilted static, constant velocity/acceleration with irregular dt, tilted known rotations (25/20/85 deg), three-axis known angular velocity, circle, stop-go, ZUPT, bias estimation, calibration formula, device-time matching and error cases (missing/duplicate/non-increasing), IMU-only rest candidates (end, middle, none), and regression of CV0/ACC0/INS0 against the earlier baseline trajectories E1/E3/E5 (max difference < 1e-6 m).

## Reproduce
```bash
python scripts/01_prepare_records.py         # per-record CSVs (exported from the bags with 00_extract_in_docker.py)
python scripts/test_imucore.py               # tests, exit code != 0 on failure
for r in D2 G4_1613 G4_1616 G4_1620; do python scripts/run_record.py $r; done
python scripts/make_comparison.py && python scripts/finalize_readme.py
```
Files: `results/<record>/metrics.csv` (all versions), `traj/` (10 Hz trajectories), `windows.csv`, `init_tilt.csv`, `rest_window_residuals.csv`, `gyro_residual_bias.csv`, `sensitivity.csv`, `time_base.csv`, `tilt_difference_timeseries.csv`; `results/comparison/overview_table.csv` (all records and versions); figures `results/comparison/<record>/Fig01-Fig13`.
