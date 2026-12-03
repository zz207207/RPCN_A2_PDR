# RPCN A2 – Pedestrian Dead Reckoning: IMU data extraction, calibration and validation (Person 1)

## 1. Project Overview

Course: University of Twente, Robotic Perception (RPCN), **Assignment A2 – Pedestrian Dead Reckoning**
([course repository](https://github.com/vlehtola/slam-course), [assignment text](https://github.com/vlehtola/slam-course/blob/main/RPCN_PART_A2/Assignment.md)).

This repository contains the work of **Person 1: IMU data extraction, calibration and validation** for Group 14:

1. raw IMU data extracted from the Group 14 rosbag (Docker + ROS, as required by the course),
2. the same data corrected with the final A1 calibration parameters,
3. numerical and unit validation of both files.

**Not done here** (Person 2 / Person 3): orientation, velocity and position integration, trajectory plots, discussion of drift.

## 2. Data Source

| Item | Value |
|---|---|
| Source | Course-provided SURFdrive share (access link not recorded here), folder `Group 14` |
| Main bag | `_202611301638.46.bag` (2 113 841 343 B, ROS1 bag v2.0, dynamic walking recording, `/imu/data` first sample at 2026-11-30 15:38:49 UTC) |
| IMU topic used | `/imu/data` (`sensor_msgs/Imu`, frame `imu_link`) |
| Samples / duration / rate | 16 367 messages, 163.66 s, nominal 100 Hz (measured mean 100.002 Hz) |
| Device | Xsens MTi-300 **as stated in the A1 report**. The bag itself contains no IMU serial number or model; the driver in the course image is `xsens_mti_driver` 0.2021.4 (Xsens MTi family). |
| Other IMU-related topics in the bag | `/imu/acceleration`, `/imu/angular_velocity`, `/imu/mag`, `/imu/time_ref`, `/temperature`, `/filter/quaternion`, `/filter/free_acceleration` (extracted for reference, see `data/processed/Group_14__202611301638.46/`) |

The share contains two folders that can belong to Group 14 (`Group 14` and `2026ppdgroup14`); which one is official has not been confirmed by the course. `Group 14` was used (its only bag with IMU data is the main bag). The three bags of `2026ppdgroup14` were also extracted but are not used.
The share contains no static calibration bag; the A1 static calibration comes from the A1 report.

**The raw bag is not in this repository**: a single bag is >2 GB, above GitHub's 100 MB file limit, and it is course data. Checksums are in [docs/SHA256SUMS_raw.txt](docs/SHA256SUMS_raw.txt); [scripts/download_group14.sh](scripts/download_group14.sh) re-downloads it.

## 3. Processing Workflow

```
ROS bag ──► Docker/ROS extraction ──► raw IMU CSV ──► quality control ──► A1 bias + scale-factor correction ──► calibrated IMU CSV ──► numerical + unit validation
```

* **Extraction (course-conform):** image `rpcna` built from the course `Dockerfile` (ROS Noetic, rosbag 1.17.4). Inside the container the bag is read directly with the ROS `rosbag` API (no playback, so no first/last message can be lost to subscriber start-up order); `rostopic echo -b … -p /imu/data` is used as a second cross-check. Header time stamp and bag recording time are stored separately.
* **Cross-check:** an independent extraction with the Python `rosbags` library gives **identical** output (see Section 6).
* **Quality control:** sampling, gaps, duplicates, statistics, static phases ([docs/DATA_NOTES.md](docs/DATA_NOTES.md), `results/*/qc.json`).
* **Calibration:** A1 parameters applied per axis (Section 4); no filtering, interpolation, resampling, gravity removal or integration.

## 4. Calibration Method

Parameters: A1 report of Group 14 (`IMU_Calibration_Report_A1_Group14.pdf`), Table 1, row *Recommended (mean)*, device Xsens MTi-300, local gravity used in A1: 9.81255 m/s². They were taken over as given and were not re-estimated. (The PDF itself was not available on the server; only the unit conversions were re-checked.)

| Parameter | x | y | z | Report unit | SI value |
|---|---|---|---|---|---|
| Accelerometer bias | −25.3 | 54.6 | 12.5 | mm/s² | −0.0253, 0.0546, 0.0125 m/s² |
| Accelerometer scale-factor error | 156 | −582 | 58 | ppm | 1.56e-4, −5.82e-4, 5.8e-5 |
| Gyroscope bias | −5.03 | −0.37 | −2.87 | mrad/s | −0.00503, −0.00037, −0.00287 rad/s |
| Gyroscope scale-factor error | 0 | 0 | 0 | – | 0 |

Machine-readable: [config/calibration.json](config/calibration.json).

Error model and correction (per axis, float64):

```
measurement = (1 + scale) · true + bias + noise
calibrated  = (raw − bias) / (1 + scale)
```

* The gyroscope scale factor is 0 because the static A1 experiment **cannot estimate it reliably**, not because the true scale-factor error is zero. The gyroscope therefore receives a bias correction only.
* The accelerometer Z scale factor (58 ppm) has a large estimation uncertainty in A1 but is the A1 recommendation and is used as is. The alternative from the placement-model sensitivity analysis ([318, −439, 112] ppm) is **not** used.

## 5. Data Format and Units

Columns (identical in `imu_raw.csv`, `imu_raw_docker.csv`, `imu_calibrated.csv`; one row per `/imu/data` message, 16 367 rows):

| Column | Meaning | Unit |
|---|---|---|
| `bag_time_ns` | bag recording time of the message | integer ns, Unix epoch |
| `header_stamp_ns` | `header.stamp` of the message | integer ns, Unix epoch |
| `rel_time_s` | `header_stamp_ns` minus the first header stamp | s |
| `seq` | `header.seq` (contiguous) | – |
| `frame_id` | `imu_link` | – |
| `ax, ay, az` | `linear_acceleration` | m/s² |
| `gx, gy, gz` | `angular_velocity` | rad/s |

* **Acceleration is specific force and includes gravity** (static ‖a‖ ≈ 9.82 m/s², +Z ≈ +g). It is *not* gravity-free motion acceleration.
* **Angular velocity is in rad/s**: ROS message definition + Xsens driver/SDK source (no deg→rad conversion, SDK declares rad/s) + agreement with the device's own orientation output (see Section 6). There is **no external physical reference** (e.g. turntable) – see Limitations.
* Values are stored with `repr()` (exact float64 round trip). `imu_calibrated.csv` differs from `imu_raw.csv` only in the six measurement columns.

**Three different times**

| Time | Where | What it is |
|---|---|---|
| header timestamp | `header_stamp_ns` | Written by the driver as the **host time at which the packet arrived** (`ros::Time::now()` in the XDA callback, `xdacallback.cpp:68`, driver source tag 0.2021.4; this assumes the binary in the image was built from that tag). Not the sensor's sample time. |
| bag recording timestamp | `bag_time_ns` | Time at which `rosbag record` stored the message; 0.35–4.9 ms (mean 0.65 ms) after the header stamp, not constant. Not a sampling time. |
| device time reference | `/imu/time_ref` (not in the main CSVs; `data/processed/Group_14__202611301638.46/imu_time_ref.csv`) | `sampleTimeFine` of the device clock (10 kHz counter). Every one of its 16 365 intervals is exactly 10 000 µs. It has 1 message fewer than `/imu/data` (16 366). |

**Timestamp jitter (measured, `results/docker_vs_rosbags/jitter.json`):** header interval mean 9999.8 µs, std 488.8 µs, range 4276–15263 µs; bag-time interval std 578.5 µs, range 4257–15506 µs; `seq` has no gaps, so no samples were lost. Together with the driver source this indicates that the jitter is host-side receive-time jitter, while the device samples regularly at 100 Hz. **Consequence for integration:** a per-sample dt from `np.diff(header_stamp_ns)*1e-9` contains this host jitter; the nominal dt = 0.01 s matches the device clock. Which choice is better for the trajectory was **not evaluated** here – Person 2 should pick one, state it, and keep it identical for raw and calibrated runs. The "device clock" interpretation of `time_ref` rests on the driver source and is not independently verified on the hardware.

## 6. Validation Results

All numbers come from the scripts listed in Section 9 and were produced by actually running them.

| Check | Result | Where |
|---|---|---|
| Docker/ROS vs Python `rosbags` vs `rostopic echo -b -p` | **Identical**: 16 367 rows each; first/last header stamps 1796053129836304243 / 1796053293493180140 ns; bag times, `seq`, `frame_id` equal in every row; six axes bit-identical (max abs diff 0.0); `imu_raw.csv` and `imu_raw_docker.csv` byte-identical text | [results/docker_vs_rosbags/compare.json](results/docker_vs_rosbags/compare.json), [docs/DOCKER_EXTRACTION.md](docs/DOCKER_EXTRACTION.md) |
| Data quality (main bag) | no NaN, no duplicate or non-monotonic stamps, no `seq` gaps; ‖a‖ mean 9.854 m/s²; last 5.66 s static, no static start | [results/Group_14__202611301638.46/qc.json](results/Group_14__202611301638.46/qc.json) |
| Calibrated CSV, full row-by-row forward check | **PASS** (all 16 367 rows × 6 axes within 1e-10 abs + 1e-12 rel; max abs error 0 for all axes, i.e. the file equals the independently recomputed values exactly) | [results/calibration_validation/validation_report.md](results/calibration_validation/validation_report.md) |
| Inverse reconstruction (cal·(1+s)+b vs raw) | **PASS**; max abs error: ax 1.1e-16, ay 2.2e-16, az 1.8e-15, gx 1.4e-17, gy 1.4e-17, gz 2.8e-17; RMSE ≤ 1.4e-17 | same report |
| Structure | **PASS**: identical row count, columns, order, `bag_time_ns`, `header_stamp_ns`, `rel_time_s`, `seq`, `frame_id`; integer-ns stamps; strictly increasing | same report |
| Validator self-test | **PASS**: deliberately wrong calibrations (wrong sign, 1 ppm off, 1 µrad/s off, no calibration) are all flagged | same report |
| Gyro unit | rad/s supported: integrating raw gyro as rad/s reproduces the device-orientation rotation (3 s windows: slope **0.9995**, median residual 0.017 rad; 8 turn segments: integrated angle within 1.3 % of the quaternion angle, residual rotation ≤ 0.033 rad); as deg/s the slope would be 0.0174 | [results/unit_validation/unit_validation_report.md](results/unit_validation/unit_validation_report.md) |
| Accelerometer unit/content | m/s², specific force: static ‖a‖ = 9.8248 (raw) / 9.8142 (calibrated) vs g = 9.81255 m/s²; ratio to g 1.0012 | same report |

Effect of the calibration: corrections are +0.0253 / −0.0548 / −0.0131 m/s² (ax/ay/az mean) and +0.00503 / +0.00037 / +0.00287 rad/s (gx/gy/gz); standard deviations change in the 4th–5th digit ([plot](results/calibration_validation/calibration_compare.png)). Raw–vs–calibrated differences in whole-recording means do **not** show that the calibration is valid, and the one 5.66 s static window cannot show it either.

## 7. Repository Structure

```
README.md
config/
  calibration.json                       A1 parameters, units, source, model, caveats
data/processed/
  imu_raw.csv                            raw /imu/data six axes (Python rosbags extraction)
  imu_raw_docker.csv                     same, extracted in Docker/ROS (calibration input)
  imu_calibrated.csv                     A1-calibrated six axes
  imu_rostopic_echo_p.csv                `rostopic echo -b -p /imu/data` output (cross-check)
  Group_14__202611301638.46/             all extracted IMU-related topics of the main bag (+ topic_summary.json)
  2026ppdgroup14__*/                     same for the three bags of the other Group-14 folder (not used)
scripts/
  inspect_remote_bag.py, download_group14.sh      peek at / download bags
  extract_imu.py                                  Python rosbags extraction
  docker_extract_imu.py, run_docker_extract.sh    Docker + ROS extraction (+ rostopic echo)
  qc_imu.py                                       quality control + raw plots
  compare_extractions.py                          Docker vs rosbags vs rostopic, jitter analysis
  calibrate_imu.py                                applies the A1 calibration
  validate_calibration.py                         independent row-by-row validation of the calibration
  validate_units.py                               gyro/accel unit validation
results/
  Group_14__202611301638.46/, 2026ppdgroup14__*/  qc.json, imu_raw_overview.png
  docker_vs_rosbags/                              compare.json, jitter.json, jitter_header_vs_bag.png
  calibration_validation/                         validation.json, validation_report.md, calibration_compare.png, correction_applied.png
  unit_validation/                                unit_validation_report.md, unit_validation.json, driver_source_evidence.md, gyro_unit_hypotheses.png
docs/
  DOCKER_EXTRACTION.md, DATA_NOTES.md             detailed notes (Chinese)
  docker_build.log, docker_env.txt, docker_rosbag_info.txt, course_Dockerfile.txt, course_run_docker.sh.txt, ros_sensor_msgs_Imu_definition.txt, SHA256SUMS_raw.txt
```

Key links: [raw CSV](data/processed/imu_raw.csv) · [calibrated CSV](data/processed/imu_calibrated.csv) · [calibration config](config/calibration.json) · [calibration validation](results/calibration_validation/validation_report.md) · [unit validation](results/unit_validation/unit_validation_report.md) · [Docker extraction notes](docs/DOCKER_EXTRACTION.md) · [data notes](docs/DATA_NOTES.md) · [jitter figure](results/docker_vs_rosbags/jitter_header_vs_bag.png).

## 8. Handover to Person 2

For the PDR experiments you only need these two files (same repository, [GitHub "raw" download links](https://github.com/zz207207/RPCN_A2_PDR/raw/main/data/processed/imu_raw.csv)):

* [`data/processed/imu_raw.csv`](https://github.com/zz207207/RPCN_A2_PDR/raw/main/data/processed/imu_raw.csv)
* [`data/processed/imu_calibrated.csv`](https://github.com/zz207207/RPCN_A2_PDR/raw/main/data/processed/imu_calibrated.csv)
* (parameters for reference: [`config/calibration.json`](config/calibration.json))

The two CSVs have the same columns, the same 16 367 rows in the same order and the same timestamps; **only the six measurement columns differ** (raw vs A1-corrected). This was verified row by row.

Please note:

* **Do not apply bias or scale-factor correction again** to `imu_calibrated.csv`. Use `imu_raw.csv` for the "without calibration" comparison.
* The accelerometer output is **specific force including gravity**, not motion acceleration in the navigation frame. Gravity and orientation have to be handled explicitly before any double integration.
* Use **exactly the same integration algorithm, initial conditions and time handling** for the raw and the calibrated run, otherwise the comparison measures the algorithm, not the calibration.
* Choose dt deliberately: per-sample `np.diff(header_stamp_ns)*1e-9` (contains host-side jitter, 4.3–15.3 ms) or the nominal 0.01 s (matches the device clock); see Section 5. Do not use `bag_time_ns` as sampling time.
* With the constant-velocity 2-D approach suggested in the assignment (v = (1, 0)), the position depends on the integrated heading, i.e. on the **gyroscope**. The accelerometer calibration then does not directly influence the position.
* The A1 gyroscope scale factor was not estimated (set to 0), so only a bias correction is applied to the gyro.

## 9. Reproducibility

Requirements: Docker (user in the `docker` group), Python 3 with a venv (tested with 3.14), ~8 GB disk for the 4 bags used.
Run all commands from the repository root; the raw bag must be at `data/raw/Group_14/_202611301638.46.bag`.

```bash
python3 -m venv .venv && .venv/bin/pip install rosbags numpy pandas matplotlib

# 0) download the bags (needs the course share token) and verify with docs/SHA256SUMS_raw.txt
SHARE_TOKEN=<token> bash scripts/download_group14.sh

# 1) build the course image, then Docker + ROS extraction -> data/processed/imu_raw_docker.csv, imu_rostopic_echo_p.csv
git clone https://github.com/vlehtola/slam-course.git && (cd slam-course/RPCN_PART_A2 && docker build . -t rpcna)
bash scripts/run_docker_extract.sh

# 2) Python rosbags extraction (cross-check) -> data/processed/imu_raw.csv
.venv/bin/python scripts/extract_imu.py data/raw/Group_14/_202611301638.46.bag data/processed/Group_14__202611301638.46
cp data/processed/Group_14__202611301638.46/imu_raw.csv data/processed/imu_raw.csv
.venv/bin/python scripts/qc_imu.py data/processed/Group_14__202611301638.46 results/Group_14__202611301638.46

# 3) consistency + jitter
.venv/bin/python scripts/compare_extractions.py

# 4) calibration and validation
.venv/bin/python scripts/calibrate_imu.py            # -> data/processed/imu_calibrated.csv
.venv/bin/python scripts/validate_calibration.py     # exit code 1 if any check fails
.venv/bin/python scripts/validate_units.py           # gyro/accel unit check
```

`validate_units.py` additionally reads the reference topics extracted by step 2. The driver-source part of the unit validation was done by reading `https://github.com/nobleo/xsens_mti_driver` at tag `0.2021.4` (excerpts in `results/unit_validation/driver_source_evidence.md`).

## 10. Limitations

* **Same physical IMU not confirmed.** The A1 report names an Xsens MTi-300; the A2 bag has no IMU serial number or model (`/diagnostics` only lists Hokuyo lasers). Axis definitions of the A1 static experiment versus `imu_link` were not cross-checked.
* **Gyroscope scale factor** could not be estimated reliably by the static A1 experiment and is set to 0; the gyroscope is only bias-corrected.
* **Calibration parameters** were transcribed from the A1 report (PDF not available on the server). The accelerometer Z scale factor has a large uncertainty.
* **Static calibration does not prove dynamic accuracy.** Row-by-row validation shows that the file contains exactly the A1 correction; it does not show that trajectory accuracy improves. The single static window (last 5.66 s, orientation/temperature unknown) is informational only.
* **Unit validation has no truly independent reference.** The gyro unit is supported by driver source, SDK header and consistency with the *device's own* orientation output (not external ground truth); no turntable or measured turn angle. The Xsens official documentation was not consulted, and the installed driver binary was not verified against the source tag. The residual (~1.7 %) does not allow any statement about the gyro scale factor.
* **Time reference:** the statements that `header.stamp` is host receive time and `time_ref` the device clock come from the driver source (tag 0.2021.4), not from experiments on the hardware. Which dt is best for integration is not evaluated.
* **Data folder:** which of `Group 14` / `2026ppdgroup14` is the official Group-14 data is not confirmed by the course.
