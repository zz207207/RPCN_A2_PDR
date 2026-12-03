# IMU unit validation (gyroscope and accelerometer)

Scope: dynamic Group14 bag `_202611301638.46.bag`, topic `/imu/data`. All numbers below come from
`scripts/validate_units.py` (raw numbers in `unit_validation.json`, figure `gyro_unit_hypotheses.png`) and from reading the driver source.
Three kinds of evidence are kept apart; none of them is an external physical reference (see "What is NOT established").

## Evidence 1 — ROS message specification (specification only)
- Bag message type: `sensor_msgs/Imu`, md5 `6a62c6daae103f4ff57a132d6f95cec2` (`docs/docker_rosbag_info.txt`).
- Definition read inside the course image (`docs/ros_sensor_msgs_Imu_definition.txt`): *"Accelerations should be in m/s^2 (not in g's), and rotational velocity should be in rad/sec"*.
- This says what a compliant driver must publish; it does not show that this driver complies.

## Evidence 2 — driver source and Xsens SDK (code reading)
- Driver in the course image: `ros-noetic-xsens-mti-driver 0.2021.4` (`docs/docker_env.txt`), maintained by Xsens; ROS distro source repo `https://github.com/nobleo/xsens_mti_driver` (rosdistro `noetic/distribution.yaml`). I read tag `0.2021.4` (commit `a9f840bf42985e32b27c7bf9df4158ab0444bfab`). The image only contains the compiled binary, so that the binary was built from exactly this source is an **assumption** (same version number).
- Gyro: `src/messagepublishers/imupublisher.h:86` `containsCalibratedGyroscopeData()`, `:103` `XsVector g = packet.calibratedGyroscopeData();`, then `gyro.x = g[0]` … copied straight into `angular_velocity` — **no deg→rad conversion in the driver**. Same in `angularvelocitypublisher.h:65-69` (`/imu/angular_velocity`).
- SDK: `lib/xspublic/xstypes/xsdatapacket.cpp:845-847` `XsDataPacket_calibratedGyroscopeData` = `genericGet(…, XDI_RateOfTurn)` (no scaling); `lib/xspublic/xstypes/xsdataidentifier.h:152` `XDI_RateOfTurn = 0x8020, //!< Rate of turn data in rad/sec`.
- Accelerometer: `imupublisher.h:87,112` `packet.calibratedAcceleration()` → `linear_acceleration` (`:150`) (`accelerationpublisher.h:61` same value on `/imu/acceleration`); `xsdataidentifier.h:131` `XDI_Acceleration = 0x4020, //!< Acceleration output in m/s2`; `:132` `XDI_FreeAcceleration … in m/s2`. So `/imu/data.linear_acceleration` is the **calibrated accelerometer output (specific force, gravity included)**, not the gravity-free `freeAcceleration` (published separately on `/filter/free_acceleration`, `freeaccelerationpublisher.h:55,62`).
- The Xsens official documentation (MT Low Level Communication Documentation) was **not** consulted; only the SDK header comment above.
- The driver at this tag does not configure the output unit/rate (no `XDI_*` configuration in `src/*.cpp`); the device uses its stored output configuration (set e.g. in MT Manager). The `Imu` covariance fields are all 0 (= unknown, per the message definition) because the optional `*_stddev` parameters were not set (`imupublisher.h:39-80`).
- Time stamps (relevant to the jitter question): `src/xdacallback.cpp:68` `ros::Time now = ros::Time::now();` in `onLiveDataAvailable` → `RosXsDataPacket(now, *packet)` (`:79`); e.g. `imupublisher.h:123` `msg.header.stamp = timestamp;`; every publisher uses this as `header.stamp`. **So `header.stamp` is the host time when the packet arrived in the XDA callback, not the device sample time.** `/imu/time_ref` (`timereferencepublisher.h:59,70,72`) carries `packet.sampleTimeFine()` (device clock, 10 kHz resolution) as `time_ref` and the same host stamp as header.

## Evidence 3 — data cross-check of the gyro unit (local integration, units test only)
Method: take 3-D rotations, not Z-only headings. For a window [i, j], integrate the raw body-frame gyro (trapezoid mid-rate × header-stamp dt, composed as `R = Π exp([ω dt]×)`) under H_A (values are rad/s) and H_B (values are deg/s, i.e. × π/180), and compare with the relative rotation `R_i^T R_j` from the orientation quaternion in the same `/imu/data` messages. No assumption is made about the true turn angle.
Caveat on the reference: the quaternion is the MTi's internal fusion output (`/imu/data.orientation` and `/filter/quaternion` are identical, max diff 0.0 over 16366 matched rows). It is **not an external ground truth**, but it is computed on the device in SI and does not pass through the driver's gyro field, so it can reveal a unit/scale mistake in `angular_velocity`.

Automatically detected turning segments (smoothed |ω| > 0.4 rad/s, padded 1 s):

| segment (s) | quaternion rotation (rad) | gyro integral H_A (rad/s) | gyro integral H_B (deg/s) | residual angle H_A (rad) |
|---|---|---|---|---|
| 17.2–22.7 | 3.097 | 3.100 | 0.056 | 0.008 |
| 42.6–46.2 | 1.540 | 1.537 | 0.027 | 0.018 |
| 52.5–56.6 | 1.483 | 1.501 | 0.026 | 0.033 |
| 67.6–71.8 | 1.558 | 1.550 | 0.027 | 0.018 |
| 92.7–99.6 | 2.753 | 2.747 | 0.062 | 0.020 |
| 120.8–124.8 | 1.573 | 1.557 | 0.027 | 0.026 |
| 134.7–138.8 | 1.472 | 1.485 | 0.026 | 0.023 |
| 141.8–145.6 | 1.592 | 1.571 | 0.027 | 0.027 |

All 3 s windows with quaternion rotation > 0.3 rad (40 windows, 0.33–2.48 rad), slope of gyro-integrated angle vs quaternion angle (expected 1 if the hypothesis is right):

| hypothesis | slope | median ratio | median residual angle |
|---|---|---|---|
| H_A: rad/s (header dt) | **0.9995** | 0.9987 | 0.017 rad |
| H_A with nominal dt = 0.01 s | 0.9995 | 0.9986 | 0.017 rad |
| H_B: deg/s (expected ratio if true: 1) | 0.0174 | 0.0174 | 1.11 rad |

Result: H_B is rejected by a factor of ~57; H_A agrees with the device orientation to about 1–2 % (median residual 0.017 rad, i.e. ~1.7 % of the rotation; part of it is the quaternion filter's own corrections, bias, integration scheme and timestamp jitter — not separated). The residual is far too large to say anything about the ppm-level scale factor.

## Evidence 4 — accelerometer unit and content
Static window (heuristic, 1 s windows with mean |ω| < 0.05 rad/s and std(|a|) < 0.1 m/s²): the last 5.66 s of the recording (158.0–163.7 s), 566 samples; no static segment at the start.

| quantity | value |
|---|---|
| mean ‖a‖ raw | 9.8248 m/s² (std 0.057) |
| mean ‖a‖ A1-calibrated | 9.8142 m/s² |
| A1 local gravity | 9.81255 m/s² |
| raw − g / calibrated − g | +0.0122 / +0.0017 m/s² |
| ‖a‖ / g (would be ≈ 1 if the unit were g) | 1.0012 → the unit is m/s², not g |
| mean vector (raw) | (−0.360, −0.572, +9.800) m/s² → +Z carries +g |
| `/imu/data` accel vs `/imu/acceleration` | identical (16366 rows, max diff 0.0) |
| ‖`/filter/free_acceleration`‖ static / dynamic | 0.147 / 0.838 m/s² (gravity-removed estimate from the device filter) |

Reading: `linear_acceleration` contains gravity (specific force): ‖a‖ ≈ g when static, while the device's gravity-free output is ≈ 0.15 m/s² in the same window. The name `linear_acceleration` should not be read as motion acceleration. The single short static window cannot prove the calibration (orientation and temperature unknown); nothing was adjusted to match g.

## What is NOT established
- No external physical reference (e.g. a turntable or a measured turn angle) was available, so a true physical-experiment verification of the gyro unit has **not** been done. The unit is supported by the driver source, the SDK header comment, and consistency with the device's own orientation output.
- The Xsens official documentation was not consulted; the installed binary was not verified to match the source tag.
- The scale factor (ppm level) of the gyro cannot be resolved by this test.

## Conclusion
- Accelerometer: m/s² (specific force, gravity included): source + static data, consistent.
- Gyroscope: rad/s: ROS spec + driver/SDK source + agreement with device orientation (slope 0.9995 vs 0.0174 for deg/s). Evidence level: strong for "rad/s, not deg/s", with the reference limitation above.
