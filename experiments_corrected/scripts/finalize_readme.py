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

def v(rec, key, cal, col):
    return val(rec, key, cal, col)


chk = []
for rec in ["D2", "G4_1613", "G4_1616", "G4_1620"]:
    rr = pd.read_csv(f"results/{rec}/rest_window_residuals.csv")
    end_a1 = rr[(rr.calibration == "A1") & (rr.window == "end")].iloc[0]
    chk.append([rec, "%.1f -> %.1f" % (v(rec, "INS1", "raw", "tilt_diff_vs_device_mean_deg"), v(rec, "INS1", "A1", "tilt_diff_vs_device_mean_deg")),
                "%.0f -> %.0f" % (v(rec, "INS1", "raw", "horizontal_end_m"), v(rec, "INS1", "A1", "horizontal_end_m")),
                "%.1f -> %.1f" % (v(rec, "INS_A", "raw", "vertical_end_m"), v(rec, "INS_A", "A1", "vertical_end_m")),
                "%.0f -> %.0f" % (v(rec, "INS_A", "raw", "horizontal_end_m"), v(rec, "INS_A", "A1", "horizontal_end_m")),
                "%.1f -> %.1f" % (v(rec, "CV1", "raw", "total_heading_change_deg"), v(rec, "CV1", "A1", "total_heading_change_deg")),
                "(%.4f, %.4f, %.4f)" % (end_a1.gyro_mean_x, end_a1.gyro_mean_y, end_a1.gyro_mean_z)])
chk = pd.DataFrame(chk, columns=["record", "gyro-only tilt diff to device (mean) raw -> A1 [deg]", "INS1 horizontal end raw -> A1 [m]", "INS_A vertical end raw -> A1 [m]",
                                 "INS_A horizontal end raw -> A1 [m]", "CV1 heading change raw -> A1 [deg]", "A1 gyro mean in the end candidate [rad/s]"])
txt = head + """
## A1 on Group4: how it was applied and what the data show
Group4 is treated as the **same physical device** as Group14 (stated by the user); the bags do not record model or serial number, so this cannot be verified from the data. A1 (ba, sa, bg, sg = 0) is applied unchanged to all four records, with no re-estimation. Effect of A1 per record:

""" + md(chk) + """

- Consistent across all four records: A1 brings the gyro-only attitude closer to the device attitude (mean tilt difference 5.3-6.0 deg -> 0.8-1.5 deg), lowers the gyro-only 3D end displacement 3-8 times, and shifts the gyro heading change by +30 to +32 deg (raw -24 to -33 deg -> -2 to +8 deg), about the size expected from bg_z = -0.0029 rad/s over 165-174 s (27 deg). This supports the A1 gyro bias being appropriate for these records. It is consistency with another sensor output (the device attitude), not proof against ground truth.
- Vertical: A1 removes the z bias in D2 (158.7 -> 4.7 m), G4_1616 (187.0 -> 38.3 m) and G4_1620 (183.2 -> 6.0 m); in G4_1613 the vertical result got larger (159.6 -> 321.6 m) because that record starts with a wrong device quaternion tilt (see C).
- Horizontal: A1 does not reduce the horizontal end displacement of the device-attitude version (D2 400 -> 507, G4_1616 102 -> 191, G4_1620 333 -> 447, G4_1613 4476 -> 4593 m).
- Not resolved: the A1 gyro mean in the Group4 end candidates stays +0.010 to +0.022 rad/s in z (D2: -0.005), so either those end candidates are not at rest or the gyro z bias differs somewhat between sessions.

""" + g4 + """

## Cross-record summary (estimated displacements; before -> after)
""" + md(summ) + """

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
`python scripts/test_imucore.py` -> @@NP@@ of @@NT@@ pass (`results/test_results.csv`): static, tilted static, constant velocity/acceleration with irregular dt, tilted known rotations (25/20/85 deg), three-axis known angular velocity, circle, stop-go, ZUPT, bias estimation, calibration formula, device-time matching and error cases, IMU-only rest candidates (end, middle, none), and regression of CV0/ACC0/INS0 against the earlier baseline trajectories E1/E3/E5 (max difference < 1e-6 m).

## Reproduce
```bash
python scripts/01_prepare_records.py         # per-record CSVs (exported from the bags with 00_extract_in_docker.py)
python scripts/test_imucore.py               # tests, exit code != 0 on failure
for r in D2 G4_1613 G4_1616 G4_1620; do python scripts/run_record.py $r; done
python scripts/make_comparison.py && python scripts/finalize_readme.py
```
Files: `results/<record>/metrics.csv` (all versions), `traj/` (10 Hz trajectories), `windows.csv`, `init_tilt.csv`, `rest_window_residuals.csv`, `gyro_residual_bias.csv`, `sensitivity.csv`, `time_base.csv`, `tilt_difference_timeseries.csv`; `results/comparison/overview_table.csv` (all records and versions); figures `results/comparison/<record>/Fig01-Fig13`. The earlier deliverables (`experiments/`, `experiments_extension/`) are the "before" records and are unchanged.
""".replace("@@NP@@", str(int(tests["pass"].sum()))).replace("@@NT@@", str(len(tests)))
open("results/comparison/README.md", "w").write(txt)
print(len(txt), "chars")
