# Calibration validation report

Overall: **PASS**  (rows: 16367, every row and every axis checked; tolerance |diff| <= 1e-10 + 1e-12*|expected|)

Independent implementation: plain-Python float64 per element; does not import `calibrate_imu.py`.

| # | Check | Result | Detail |
|---|---|---|---|
| 1 | row counts equal (raw, docker, calibrated) | **PASS** | 16367, 16367, 16367 |
| 2 | column names identical in the three CSVs | **PASS** | bag_time_ns,header_stamp_ns,rel_time_s,seq,frame_id,ax,ay,az,gx,gy,gz |
| 3 | imu_raw.csv and imu_raw_docker.csv identical (text, every cell) | **PASS** |  |
| 4 | non-measurement columns (bag_time_ns, header_stamp_ns, rel_time_s, seq, frame_id) identical row by row, same order | **PASS** | differing rows: 0 |
| 5 | timestamps are plain integer nanosecond strings | **PASS** |  |
| 6 | header_stamp_ns strictly increasing (no duplicates, monotonic) | **PASS** | duplicates=0 |
| 7 | bag_time_ns strictly increasing | **PASS** | duplicates=0 |
| 8 | seq contiguous | **PASS** |  |
| 9 | rel_time_s == (header_stamp_ns - first)*1e-9 within 1e-9 s | **PASS** |  |
| 10 | frame_id constant | **PASS** | imu_link |
| 11 | no NaN/Inf/empty in raw or calibrated measurements | **PASS** |  |
| 12 | parameters typed here equal config/calibration.json | **PASS** |  |
| 13 | forward: all 6 axes, all rows within atol 1e-10 + rtol 1e-12*|expected| | **PASS** | max abs error over all axes = 0.000e+00 |
| 14 | gyro: (raw-b)/1.0 identical to raw-b for every row | **PASS** |  |
| 15 | inverse: cal*(1+s)+b reproduces raw within tolerance (all rows, all axes) | **PASS** | max abs error = 1.776e-15 |
| 16 | calibrated CSV text round-trips float64 exactly (repr precision) | **PASS** |  |
| 17 | self-test: validator flags every deliberately wrong calibration (count > 0) | **PASS** | {'wrong sign of ax bias': 16367, 'ay scale off by 1 ppm': 16365, 'gz bias off by 1e-6 rad/s': 16367, 'uncalibrated (raw) data': 98202} |

## Forward check: calibrated CSV vs independently computed expected

| axis | max abs error | mean abs error | RMSE | samples over tolerance | worst row (CSV line / seq / header_stamp_ns) |
|---|---|---|---|---|---|
| ax | 0.000e+00 | 0.000e+00 | 0.000e+00 | 0 | 2 / 170 / 1796053129836304243 |
| ay | 0.000e+00 | 0.000e+00 | 0.000e+00 | 0 | 2 / 170 / 1796053129836304243 |
| az | 0.000e+00 | 0.000e+00 | 0.000e+00 | 0 | 2 / 170 / 1796053129836304243 |
| gx | 0.000e+00 | 0.000e+00 | 0.000e+00 | 0 | 2 / 170 / 1796053129836304243 |
| gy | 0.000e+00 | 0.000e+00 | 0.000e+00 | 0 | 2 / 170 / 1796053129836304243 |
| gz | 0.000e+00 | 0.000e+00 | 0.000e+00 | 0 | 2 / 170 / 1796053129836304243 |

## Inverse check: reconstructed raw vs raw CSV

| axis | max abs error | mean abs error | RMSE | samples over tolerance | worst row (CSV line / seq / header_stamp_ns) |
|---|---|---|---|---|---|
| ax | 1.110e-16 | 8.550e-19 | 6.487e-18 | 0 | 816 / 984 / 1796053137975042902 |
| ay | 2.220e-16 | 2.794e-18 | 1.272e-17 | 0 | 14959 / 15127 / 1796053279403214812 |
| az | 1.776e-15 | 1.085e-19 | 1.388e-17 | 0 | 3423 / 3591 / 1796053164045353051 |
| gx | 1.388e-17 | 1.870e-18 | 4.957e-18 | 0 | 190 / 358 / 1796053131716199330 |
| gy | 1.388e-17 | 1.492e-20 | 3.066e-19 | 0 | 3083 / 3251 / 1796053160645491221 |
| gz | 2.776e-17 | 1.273e-19 | 1.098e-18 | 0 | 2569 / 2737 / 1796053155504832290 |

## Raw vs calibrated (all rows)

| axis | raw mean | cal mean | raw std | cal std | raw min / max | cal min / max | correction mean | correction min / max |
|---|---|---|---|---|---|---|---|---|
| ax | -0.07120 | -0.04590 | 0.58901 | 0.58892 | -3.17471 / 2.01513 | -3.14892 / 2.04012 | 0.025307 | 0.024982 / 0.025791 |
| ay | -0.21525 | -0.27000 | 0.55609 | 0.55641 | -2.60027 / 2.46977 | -2.65642 / 2.41658 | -0.054757 | -0.056146 / -0.053194 |
| az | 9.81730 | 9.80423 | 0.52261 | 0.52258 | 7.70162 / 12.34859 | 7.68867 / 12.33537 | -0.013069 | -0.013215 / -0.012946 |
| gx | -0.00499 | 0.00004 | 0.06197 | 0.06197 | -0.27005 / 0.27180 | -0.26502 / 0.27683 | 0.005030 | 0.005030 / 0.005030 |
| gy | -0.00022 | 0.00015 | 0.09510 | 0.09510 | -0.36939 / 0.27517 | -0.36902 / 0.27554 | 0.000370 | 0.000370 / 0.000370 |
| gz | -0.00289 | -0.00002 | 0.26998 | 0.26998 | -1.52928 / 1.04245 | -1.52641 / 1.04532 | 0.002870 | 0.002870 / 0.002870 |

## Negative controls (self-test)

Number of (row, axis) values flagged when the checker is given a wrong calibration (must be > 0):

- wrong sign of ax bias: 16367
- ay scale off by 1 ppm: 16365
- gz bias off by 1e-6 rad/s: 16367
- uncalibrated (raw) data: 98202

Notes: the errors above are float64 round-off scale because the CSV stores `repr()` of float64 values (exact round trip); no tolerance had to be relaxed. This validates the arithmetic of the file against the stated A1 parameters, not the physical correctness of the A1 parameters.
