# D2 extension: drift analysis, device-attitude integration, ZUPT

Separate from `../experiments/` (the first delivery: six baseline runs E1-E6), which is left untouched. This folder is self-contained: it needs only `data/D2/imu_ros.csv` and regenerates everything else. Results are in `results/D2_attitude_aided/` (start with `SUMMARY.md`) and `results/validation/`.

## What is different from `../experiments/`
- `03_integrate_imu.py`: only an `if __name__ == "__main__"` guard (same numbers).
- `04_evaluate.py`: reference angles tested with `isfinite` (pandas reads "N/A" as NaN), error for zero-length confirmed stationary intervals, stale `interval_results.csv` removed when no interval is confirmed.
- New: `06` attitude-aided integration (device quaternion for rotation and gravity compensation), `07` stationary candidates + ZUPT, `08` known-motion/extraction/calibration checks, `09` comparison table, drift budget and Figures 8-12.
- `data/stationary_candidates_D2.csv`: candidates from raw IMU by a fixed rule, all unconfirmed.

## Run (from this folder; D2 only; Python with numpy, pandas, scipy, matplotlib)
```bash
python scripts/01_extract_imu.py     # imu_ros.csv -> imu_raw.csv
python scripts/02_calibrate_imu.py   # A1 calibration -> imu_calibrated.csv
python scripts/03_integrate_imu.py   # baseline E1-E6 -> results/D2/
python scripts/04_evaluate.py        # results/metrics.csv, calibration_comparison.csv
python scripts/06_attitude_aided.py
python scripts/07_stationary_zupt.py
python scripts/08_validate_integration.py
python scripts/09_compare_extensions.py
```
`imu_ros.csv` comes from `rostopic echo -b /bags/_202611301638.46.bag -p /imu/data` (see `../experiments/README.md`). Steps 01-04 here reproduce `../experiments/results` byte for byte (checked with `cmp`); the regenerated baseline files are not committed again. `05_plot_results.py` is the baseline plot script and is not needed for the extension.

## Start/end check and retrospective correction (second round)
```bash
# video + IMU at start/end (frames and frame-difference from the bag via the ROS container)
mkdir -p results/D2_video/frames
docker run --rm -u $(id -u):$(id -g) -v ~/wanting/RPCN_A2_PDR/data/raw/Group_14:/bags:ro -v $PWD/scripts:/scripts:ro \
  -v $PWD/results/D2_video:/out rpcna_learning:latest bash -c "source /opt/ros/noetic/setup.bash; python3 /scripts/10_video_extract_in_docker.py"
python scripts/11_video_check.py            # Fig 13-14, window statistics   -> results/D2_video/SUMMARY_video.md
python scripts/12_retrospective_bias.py     # v0 / residual analysis, constant-bias re-integration (R1/R2, S1/S2)
python scripts/13_overview.py               # Fig 15 (overview), Fig 16 (is the residual constant?) -> results/D2_retrospective/SUMMARY_retrospective.md
```
`08_validate_integration.py` now has 28 checks (tests 10 cover the bias estimators). `06_attitude_aided.py` gained optional `bias_world`/`bias_body` arguments (default 0: A1/A2/Z1/Z2 are byte-identical to before); `03` creates `results/D2` itself.
The retrospective version assumes rest at start and end and a constant residual; the horizontal part of that assumption is contradicted by the data (see SUMMARY_retrospective.md).

## Assumptions and limits
- Device orientation is an internal sensor-fusion output, not truth; the attitude-aided runs use no gyro data, so they cannot validate the A1 gyro calibration. Its horizontal 2D output is the x,y part of the same 3D calculation.
- Initial velocity 0 and the quiet-window thresholds are assumptions. A quiet IMU is not proof of zero velocity. All stationary intervals stay "candidate (unconfirmed)".
- No ground truth: no ATE/RPE. Route closure, equal start/end heading and height are not confirmed; end distances are estimated displacements.
