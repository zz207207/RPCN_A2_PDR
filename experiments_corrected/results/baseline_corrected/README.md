# Corrected models as the new baseline (D2 + Group4, raw and A1-calibrated)

These are the **new baseline**: the modified 2D and 3D models, run with the same code and the same rules on D2 and on the three Group4 bags (Group4 treated as the same device as Group14, so the A1 parameters are applied unchanged; raw runs are shown next to them). The original models (CV0, ACC0, INS0) appear only in brackets as the "before" value. Raw = orange, A1-calibrated = blue.

| New baseline | What it is | Change versus the original |
|---|---|---|
| 2D-CV (CV1) | heading rate = vertical component of the angular velocity, attitude tracked from the gyro; fixed 1 m/s kept as an explicit assumption | original used body gz only (wrong when the device is tilted) |
| 2D-ACC (ACC1) | per-sample attitude (device quaternion) rotates the specific force, gravity is removed, horizontal part integrated (same computation as the X/Y of INS_A) | original used body ax, ay directly with gravity and tilt ignored |
| 3D-INS (INS1) | gyro-only attitude, initial tilt from the start rest candidate of the same data (else first quaternion) | original took the tilt of the first device quaternion |
| 3D-INS aided (INS_A), shown beside INS1 | device attitude every sample | uses the device quaternion (an internal fusion output, not truth) |

No independent reference trajectory exists: end distances are estimated displacements, not localisation errors; no ATE/RPE; the route is not assumed closed; initial velocity 0 is an assumption. Details, all other versions (ZUPT, retrospective, device time, extra gyro bias), tests and the A-D classification of fixes and limits are in `../comparison/README.md`.

## Summary table (corrected baseline, with the original in brackets)

| record | calib | 2D-CV heading change [deg]: CV1 (was CV0) | 2D-ACC horizontal end [m]: ACC1 (was ACC0) | 2D-ACC median speed [m/s] | 3D-INS horizontal end [m]: INS1 (was INS0) | 3D-INS vertical end [m]: INS1 (was INS0) | INS_A horizontal end [m] | INS_A vertical end [m] |
|---|---|---|---|---|---|---|---|---|
| D2 | raw | -32.7 (was -27.1) | 400 (was 528) | 2.7 (was 5.9) | 7135 (was 8275) | 616.6 (was 683.8) | 400 | 158.7 |
| D2 | A1 | -2.1 (was -0.2) | 507 (was 718) | 3.9 (was 7.2) | 1340 (was 2794) | 1.2 (was 21.7) | 507 | 4.7 |
| G4_1613 | raw | -26.1 (was -24.8) | 4476 (was 2560) | 27.4 (was 17.7) | 6496 (was 31353) | 632.1 (was 3939.8) | 4476 | 159.6 |
| G4_1613 | A1 | 4.5 (was 3.4) | 4593 (was 2551) | 28.3 (was 17.0) | 835 (was 37716) | 16.1 (was 4989.8) | 4593 | 321.6 |
| G4_1616 | raw | -25.6 (was -24.2) | 102 (was 3031) | 1.0 (was 23.6) | 5078 (was 4051) | 495.5 (was 460.4) | 102 | 187.0 |
| G4_1616 | A1 | 3.9 (was 3.0) | 191 (was 3057) | 1.5 (was 22.4) | 1699 (was 2836) | 26.1 (was 6.8) | 191 | 38.3 |
| G4_1620 | raw | -24.0 (was -21.1) | 333 (was 3030) | 2.0 (was 20.7) | 7092 (was 6323) | 721.1 (was 686.1) | 333 | 183.2 |
| G4_1620 | A1 | 7.7 (was 7.5) | 447 (was 3056) | 3.6 (was 22.1) | 1825 (was 5762) | 5.4 (was 106.3) | 447 | 6.0 |

## Metrics of the assignment plan (corrected baseline)

Computed for every version of every record in `../comparison/metrics_full.csv` (120 rows) and `../comparison/calibration_comparison_full.csv` (raw vs A1, 480 rows). D_xy, heading closure and D_z are **estimated end-point displacements**, not closure errors: route closure and equal start/end heading and height are unconfirmed. Turn RMSE is N/A (no confirmed turns; no turn reference). Rest-candidate metrics use the IMU-only rest candidates (hypothesis, unconfirmed); for the 2D-CV the rest speed is the fixed 1 m/s by assumption, not a calibration failure. improvement_percent is N/A everywhere because the references are unconfirmed; absolute differences keep their sign (negative = worse with A1). No ATE/RPE.

| record | model | calib | D_xy [m] | heading closure [deg] | total heading change [deg] | D_z [m] | rest-candidate speed RMSE [m/s] | rest-candidate horizontal drift [m] |
|---|---|---|---|---|---|---|---|---|
| D2 | CV1 | raw | 11.18 | 32.71 | -32.71 | N/A (2D) | 1.0 | 6.4 |
| D2 | ACC1 | raw | 399.53 | 32.87 | -32.87 | N/A (2D) | 3.61 | 23.1 |
| D2 | INS1 | raw | 7135.39 | 27.53 | -27.53 | 616.63 | 117.29 | 748.39 |
| D2 | INS_A | raw | 399.53 | 32.87 | -32.87 | 158.68 | 4.11 | 23.1 |
| D2 | CV1 | A1 | 11.11 | 2.15 | -2.15 | N/A (2D) | 1.0 | 6.4 |
| D2 | ACC1 | A1 | 506.91 | 32.87 | -32.87 | N/A (2D) | 3.26 | 20.8 |
| D2 | INS1 | A1 | 1340.13 | 1.22 | -1.22 | 1.18 | 18.43 | 117.93 |
| D2 | INS_A | A1 | 506.91 | 32.87 | -32.87 | 4.66 | 3.26 | 20.8 |
| G4_1613 | CV1 | raw | 10.92 | 26.12 | -26.12 | N/A (2D) | 1.0 | 6.0 |
| G4_1613 | ACC1 | raw | 4475.86 | 48.68 | -48.68 | N/A (2D) | 19.62 | 100.3 |
| G4_1613 | INS1 | raw | 6495.64 | 23.2 | -23.2 | 632.08 | 70.55 | 278.6 |
| G4_1613 | INS_A | raw | 4475.86 | 48.68 | -48.68 | 159.58 | 19.63 | 100.3 |
| G4_1613 | CV1 | A1 | 15.01 | 4.54 | 4.54 | N/A (2D) | 1.0 | 6.0 |
| G4_1613 | ACC1 | A1 | 4592.57 | 48.68 | -48.68 | N/A (2D) | 19.26 | 98.93 |
| G4_1613 | INS1 | A1 | 835.43 | 4.05 | 4.05 | 16.12 | 7.28 | 29.42 |
| G4_1613 | INS_A | A1 | 4592.57 | 48.68 | -48.68 | 321.62 | 19.31 | 98.93 |
| G4_1616 | CV1 | raw | 11.37 | 25.64 | -25.64 | N/A (2D) | 1.0 | 2.9 |
| G4_1616 | ACC1 | raw | 102.47 | 18.37 | -18.37 | N/A (2D) | 0.33 | 0.92 |
| G4_1616 | INS1 | raw | 5078.14 | 21.8 | -21.8 | 495.5 | 53.45 | 93.1 |
| G4_1616 | INS_A | raw | 102.47 | 18.37 | -18.37 | 187.04 | 1.37 | 0.92 |
| G4_1616 | CV1 | A1 | 14.79 | 3.88 | 3.88 | N/A (2D) | 1.0 | 2.9 |
| G4_1616 | ACC1 | A1 | 190.91 | 18.37 | -18.37 | N/A (2D) | 0.45 | 1.2 |
| G4_1616 | INS1 | A1 | 1698.96 | 3.77 | 3.77 | 26.05 | 11.6 | 20.69 |
| G4_1616 | INS_A | A1 | 190.91 | 18.37 | -18.37 | 38.27 | 0.49 | 1.2 |
| G4_1620 | CV1 | raw | 11.95 | 23.99 | -23.99 | N/A (2D) | 1.0 | 2.3 |
| G4_1620 | ACC1 | raw | 332.93 | 10.29 | -10.29 | N/A (2D) | 2.09 | 3.24 |
| G4_1620 | INS1 | raw | 7092.2 | 19.89 | -19.89 | 721.14 | 62.94 | 82.06 |
| G4_1620 | INS_A | raw | 332.93 | 10.29 | -10.29 | 183.18 | 2.46 | 3.24 |
| G4_1620 | CV1 | A1 | 12.71 | 7.68 | 7.68 | N/A (2D) | 1.0 | 2.3 |
| G4_1620 | ACC1 | A1 | 446.95 | 10.29 | -10.29 | N/A (2D) | 1.71 | 2.86 |
| G4_1620 | INS1 | A1 | 1825.14 | 7.5 | 7.5 | 5.36 | 9.53 | 12.8 |
| G4_1620 | INS_A | A1 | 446.95 | 10.29 | -10.29 | 6.0 | 1.71 | 2.86 |

### Calibration comparison: D_xy, raw minus A1

| record | model | D_xy raw [m] | D_xy A1 [m] | raw - A1 [m] (negative = worse with A1) |
|---|---|---|---|---|
| D2 | ACC1 | 399.5 | 506.9 | -107.4 |
| D2 | CV1 | 11.2 | 11.1 | 0.1 |
| D2 | INS1 | 7135.4 | 1340.1 | 5795.3 |
| D2 | INS_A | 399.5 | 506.9 | -107.4 |
| G4_1613 | ACC1 | 4475.9 | 4592.6 | -116.7 |
| G4_1613 | CV1 | 10.9 | 15.0 | -4.1 |
| G4_1613 | INS1 | 6495.6 | 835.4 | 5660.2 |
| G4_1613 | INS_A | 4475.9 | 4592.6 | -116.7 |
| G4_1616 | ACC1 | 102.5 | 190.9 | -88.4 |
| G4_1616 | CV1 | 11.4 | 14.8 | -3.4 |
| G4_1616 | INS1 | 5078.1 | 1699.0 | 3379.2 |
| G4_1616 | INS_A | 102.5 | 190.9 | -88.4 |
| G4_1620 | ACC1 | 332.9 | 447.0 | -114.0 |
| G4_1620 | CV1 | 12.0 | 12.7 | -0.8 |
| G4_1620 | INS1 | 7092.2 | 1825.1 | 5267.1 |
| G4_1620 | INS_A | 332.9 | 447.0 | -114.0 |

## D2 (Group14, bag _202611301638.46)

<img src="D2/FigA_trajectories.png" width="1000">

<img src="D2/FigB_speed.png" width="1000">

<img src="D2/FigC_heading.png" width="1000">

<img src="D2/FigD_vertical.png" width="1000">

## Group4 _202611301613.42

<img src="G4_1613/FigA_trajectories.png" width="1000">

<img src="G4_1613/FigB_speed.png" width="1000">

<img src="G4_1613/FigC_heading.png" width="1000">

<img src="G4_1613/FigD_vertical.png" width="1000">

## Group4 _202611301616.59

<img src="G4_1616/FigA_trajectories.png" width="1000">

<img src="G4_1616/FigB_speed.png" width="1000">

<img src="G4_1616/FigC_heading.png" width="1000">

<img src="G4_1616/FigD_vertical.png" width="1000">

## Group4 _202611301620.11

<img src="G4_1620/FigA_trajectories.png" width="1000">

<img src="G4_1620/FigB_speed.png" width="1000">

<img src="G4_1620/FigC_heading.png" width="1000">

<img src="G4_1620/FigD_vertical.png" width="1000">
