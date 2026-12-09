# D2: initial velocity, residual acceleration, and a retrospective constant-bias version

Scripts: `12_retrospective_bias.py`, `13_overview.py` (plus `08_validate_integration.py`, 28/28 checks pass, tests 10 cover the estimators). Run order in the README. Local only, not pushed.

## Assumptions (explicit, unverified)
(1) device at rest in E = 159.04-163.66 s (IMU + video, `../D2_video/SUMMARY_video.md`); (2) v(0) = 0; (3) residual acceleration after gravity compensation is constant, `a_true = R f + g - b`, b constant in the world frame (main) or an accelerometer bias constant in the body frame (sensitivity). b is estimated by least squares of v_uncorrected(t) = b t over E and the whole run is re-integrated with the same attitude. Same window and method for raw and calibrated. Only the velocity constraint is used (no position closure, no shape, heading unchanged). Because the end velocity is constrained by construction, a small end velocity afterwards is not a validation.

## Results (estimated displacements, no ground truth)
| Run | Horizontal end (m) | Vertical end (m) | Max 3D speed (m/s) |
|---|---|---|---|
| E5 original 3D-INS raw / E6 calibrated | 8275 / 2794 | 684 / 21.7 | 134 / 37 |
| A1 device attitude raw / A2 calibrated | 400 / 507 | 158.7 / 4.7 | 4.4 / 5.2 |
| R1 retrospective raw / R2 calibrated | 229 / 281 | 4.8 / 1.2 | 3.1 / 3.3 |
| S1 / S2 body-frame bias (sensitivity) | 1158 / 1157 | 19.0 / 19.0 | 17.3 / 17.3 |

Estimated world-frame residual b (m/s^2): raw (0.0087, 0.0204, 0.0122); calibrated (0.0057, 0.0185, 0.0004). Corrections removed at the end: raw ~3.6 m/s horizontal and 2.0 m/s vertical; calibrated ~3.2 m/s horizontal.

## What the checks say
1. Initial velocity: small contribution. A v0 error of +-0.1 m/s changes the end displacement by at most 16 m before and 7 m after the correction (`initial_velocity_sensitivity.csv`); explaining the 3-4 m/s end velocity would need v0 of that size, which the quiet start contradicts (strong for "not the main cause", the start rest itself is moderate evidence).
2. Estimate of b is stable against the window: E, C1 (156.8-162.7 s) and 160-end give b within ~5-10% (`bias_window_sensitivity.csv`).
3. Vertical: consistent with a constant bias (strong). Residual z measured at rest 0.009-0.012 (raw) / 0.001 (calibrated) m/s^2 matches b_z 0.012 / 0.0004; z end displacement 158.7 -> 4.8 m (raw) and 4.7 -> 1.2 m (calibrated).
4. Horizontal: a constant residual is contradicted by the data (strong, `static_residual_vs_estimated_bias.csv`, Fig 16). Residual measured at rest at the start (calibrated: -0.015, -0.027) and in E (0.047, -0.104) differ in direction and size, and their angle to b (0.006, 0.019) is 140-168 degrees; the end residual (0.114) is ~6 times the run-average |b| (0.019). Raw shows the same pattern (angles 77 and 104 degrees).
5. The uncorrected velocity error is not a ramp: vy of the device-attitude run is already ~1.7 m/s at 15 s (a constant b would give 0.3 m/s), 3.8 m/s at 100 s (b t: 1.9). The error builds up during walking (Fig 16c). Cause not identified (hypotheses: attitude error during sustained acceleration/vibration, step-induced rectification, timing jitter of 4-15 ms in dt; none tested).
6. Body-frame constant bias needs |b_body| ~0.33-0.35 m/s^2, ~7 times the A1 accel bias scale and far larger than any residual measured at rest (<= 0.11 m/s^2), and gives 1157 m: rejected as implausible.
7. Hold-out inside E (estimate on the first half, speed in the second half): 4.08 -> 0.17 m/s (raw), 3.04 -> 0.29 m/s (calibrated). This only shows that the velocity inside E is consistent with a ramp; weak evidence.

## Remaining problems
- Horizontal end displacement stays 229 / 281 m. The corrected 3D speed during walking is still 2.0 m/s median (raw 1.85), max ~3.3 m/s; a plausible pedestrian speed is not established from these data but several m/s while carrying a device is high. The trajectories are not usable as positions.
- ~50% of the horizontal displacement is not explained by a constant residual (e.g. calibrated y: 506 m total, 248 m explained).
- The device yaw and the calibrated-gyro heading differ by ~32 deg at the end (see `../D2_attitude_aided/SUMMARY.md`); heading is not corrected here and is a possible cause of shape errors.
- Retrospective correction cannot run in real time, and its improvement in end displacement should not be reported as accuracy: the assumption (3) fails horizontally.

Figures: `Fig15_overview` (trajectories, speed, estimated corrections: original vs device attitude vs retrospective), `Fig16_constant_residual_check`. Table: `overview_table.csv`.
