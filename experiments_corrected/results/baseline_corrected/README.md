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
