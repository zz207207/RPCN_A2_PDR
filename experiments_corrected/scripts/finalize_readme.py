# Assemble results/comparison/README.md from the generated parts and the computed tables (run after make_comparison.py).
import numpy as np
import pandas as pd

A1 = {"bg": [-0.00503, -0.00037, -0.00287], "ba_z": 0.0125}
rows = []
for rec in ["D2", "G4_1613", "G4_1616", "G4_1620"]:
    r = pd.read_csv(f"results/{rec}/rest_window_residuals.csv")
    r = r[r["calibration"] == "raw"]
    for _, x in r.iterrows():
        rows.append([rec, x["window"], "%.1f-%.1f" % (x["start_s"], x["end_s"]), "%.4f" % x["gyro_mean_x"], "%.4f" % x["gyro_mean_y"], "%.4f" % x["gyro_mean_z"], "%.4f" % x["accel_residual_z"]])
app = pd.DataFrame(rows, columns=["record", "window", "time [s]", "raw gyro mean x [rad/s]", "y", "z", "raw accel z residual R(q)f+g [m/s^2]"])


def md(df):
    return "| " + " | ".join(df.columns) + " |\n|" + "---|" * len(df.columns) + "\n" + "\n".join("| " + " | ".join(str(v) for v in r) + " |" for r in df.values)


m = pd.read_csv("results/comparison/overview_table.csv")
def val(rec, key, cal, col):
    r = m[(m.record == rec) & (m.key == key) & (m.calibration == cal)]
    return float(r[col].iloc[0]) if len(r) else np.nan
x = []
for rec in ["D2", "G4_1613", "G4_1616", "G4_1620"]:
    for cal in (["raw", "A1"] if rec == "D2" else ["raw"]):
        x.append([rec, cal,
                  "%.1f -> %.1f" % (val(rec, "CV0", cal, "total_heading_change_deg"), val(rec, "CV1", cal, "total_heading_change_deg")),
                  "%.0f -> %.0f" % (val(rec, "ACC0", cal, "horizontal_end_m"), val(rec, "ACC1", cal, "horizontal_end_m")),
                  "%.0f -> %.0f -> %.0f" % (val(rec, "INS0", cal, "horizontal_end_m"), val(rec, "INS1", cal, "horizontal_end_m"), val(rec, "INS_A", cal, "horizontal_end_m")),
                  "%.0f -> %.0f" % (val(rec, "INS_A", cal, "horizontal_end_m"), val(rec, "INS_Z", cal, "horizontal_end_m")),
                  "%.0f" % val(rec, "INS_R", cal, "horizontal_end_m") if np.isfinite(val(rec, "INS_R", cal, "horizontal_end_m")) else "n/a",
                  "%.1f / %.1f / %.1f" % (val(rec, "INS0", cal, "tilt_diff_vs_device_mean_deg"), val(rec, "INS1", cal, "tilt_diff_vs_device_mean_deg"), val(rec, "INS1g", cal, "tilt_diff_vs_device_mean_deg")),
                  "%.0f / %.0f" % (val(rec, "INS0", cal, "vertical_end_m"), val(rec, "INS_A", cal, "vertical_end_m"))])
summ = pd.DataFrame(x, columns=["record", "calib", "2D-CV heading change CV0 -> CV1 [deg]", "2D-ACC end CV0->ACC1 [m]", "3D end INS0 -> INS1 -> INS_A [m]", "INS_A -> +ZUPT [m]",
                                "INS_R [m]", "mean tilt diff to device INS0 / INS1 / INS1g [deg]", "vertical end INS0 / INS_A [m]"])
summ = summ.rename(columns={"2D-ACC end CV0->ACC1 [m]": "2D-ACC horizontal end ACC0 -> ACC1 [m]"})
head = open("results/comparison/_d2_part.md").read()
g4 = open("results/comparison/_g4_part.md").read()
tests = pd.read_csv("results/test_results.csv")

txt = head + """
## Applicability of the A1 parameters to Group4 (checked, not assumed)
The device identity (model/serial) of Group4 is not recorded in the bags, so "same device" cannot be established. Rest-candidate means of the raw signals, against the A1 values (bg = [-0.00503, -0.00037, -0.00287] rad/s, ba_z = +0.0125 m/s^2):

""" + md(app) + """

- Accelerometer z: the raw residual after gravity compensation is +0.010 to +0.016 m/s^2 in every candidate of D2 and Group4, in line with A1's ba_z = +0.0125. This is consistent with a similar z bias but does not prove the same device.
- Gyroscope: in the Group4 end candidates the raw z mean is +0.007 to +0.019 rad/s, opposite in sign to A1's bg_z = -0.0029, and the x/y values do not match A1 either; in D2 the raw end candidate (-0.010, +0.004, -0.008) is of the same order as A1's bg. The Group4 gyro evidence does not support A1.
- Decision: **A1 is not applied to Group4**; only raw runs exist (A1-calibrated = not applicable). The static-window gyro bias (INS1g) is the only calibration-like version there, estimated from each record's own rest candidates.

""" + g4 + """

## Cross-record summary (estimated displacements; before -> after)
""" + md(summ) + """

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
`python scripts/test_imucore.py` -> @@NP@@ of @@NT@@ pass (`results/test_results.csv`): static, tilted static, constant velocity/acceleration with irregular dt, tilted known rotations (25/20/85 deg), three-axis known angular velocity, circle, stop-go, ZUPT, bias estimation, calibration formula, device-time matching and error cases (missing/duplicate/non-increasing), IMU-only rest candidates (end, middle, none), and regression of CV0/ACC0/INS0 against the earlier baseline trajectories E1/E3/E5 (max difference < 1e-6 m).

## Reproduce
```bash
python scripts/01_prepare_records.py         # per-record CSVs (exported from the bags with 00_extract_in_docker.py)
python scripts/test_imucore.py               # tests, exit code != 0 on failure
for r in D2 G4_1613 G4_1616 G4_1620; do python scripts/run_record.py $r; done
python scripts/make_comparison.py && python scripts/finalize_readme.py
```
Files: `results/<record>/metrics.csv` (all versions), `traj/` (10 Hz trajectories), `windows.csv`, `init_tilt.csv`, `rest_window_residuals.csv`, `gyro_residual_bias.csv`, `sensitivity.csv`, `time_base.csv`, `tilt_difference_timeseries.csv`; `results/comparison/overview_table.csv` (all records and versions); figures `results/comparison/<record>/Fig01-Fig13`.
""".replace("@@NP@@", str(int(tests["pass"].sum()))).replace("@@NT@@", str(len(tests)))
open("results/comparison/README.md", "w").write(txt)
print(len(txt), "chars")
