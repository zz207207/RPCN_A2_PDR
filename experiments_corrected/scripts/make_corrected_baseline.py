# Corrected models as the NEW BASELINE for every record (D2 + Group4), raw (orange) and A1-calibrated (blue).
# New baseline = CV1 (2D-CV tilt-aware heading), ACC1 (2D-ACC tilt-compensated, device attitude), INS1 (3D-INS gyro-only, start-candidate tilt),
# with INS_A (3D device-attitude) shown beside INS1 as the aided reference. The originals (CV0, ACC0, INS0) appear only as the "before" column.
# Estimated displacements only: no ground truth, no closure, no accuracy claim.
import os
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ORANGE, BLUE = "#E69F00", "#0072B2"
plt.rcParams.update({"figure.facecolor": "white", "axes.facecolor": "white", "font.size": 8, "axes.grid": True, "grid.color": "#dddddd", "grid.linewidth": 0.5})
records = {"D2": "D2 (Group14, bag _202611301638.46)", "G4_1613": "Group4 _202611301613.42", "G4_1616": "Group4 _202611301616.59", "G4_1620": "Group4 _202611301620.11"}
models = [("CV1", "2D-CV corrected (CV1)"), ("ACC1", "2D-ACC corrected (ACC1)"), ("INS1", "3D-INS corrected (INS1)"), ("INS_A", "3D-INS device attitude (INS_A, aided)")]
out = "results/baseline_corrected"
os.makedirs(out, exist_ok=True)
CAL = [("raw", ORANGE, "raw"), ("A1", BLUE, "A1-calibrated")]


def load(rec, key, c):
    return pd.read_csv(f"results/{rec}/traj/{key}_{c}.csv")


def save(fig, rec, name):
    os.makedirs(f"{out}/{rec}", exist_ok=True)
    fig.savefig(f"{out}/{rec}/{name}.png", dpi=130, bbox_inches="tight")
    plt.close(fig)
    return f"{rec}/{name}.png"


met = pd.concat([pd.read_csv(f"results/{r}/metrics.csv") for r in records])
imgs = {}
for rec in records:
    # Fig A: horizontal trajectories, one panel per model, raw and calibrated overlaid on the same axes
    fig, axes = plt.subplots(1, 4, figsize=(20, 5.2))
    for ax, (key, title) in zip(axes, models):
        xs, ys = [], []
        for c, col, lab in CAL:
            d = load(rec, key, c)
            ax.plot(d["x"], d["y"], color=col, lw=1.1, label="%s (end %.0f m)" % (lab, np.hypot(d["x"].iloc[-1], d["y"].iloc[-1])))
            ax.plot(d["x"].iloc[0], d["y"].iloc[0], "o", color=col, mfc="white", mew=1.4, ms=6)
            ax.plot(d["x"].iloc[-1], d["y"].iloc[-1], "s", color=col, ms=6)
            xs.append(d["x"]); ys.append(d["y"])
        xs, ys = pd.concat(xs), pd.concat(ys)
        pad = 0.06 * max(xs.max() - xs.min(), ys.max() - ys.min(), 1.0)
        ax.set_xlim(xs.min() - pad, xs.max() + pad); ax.set_ylim(ys.min() - pad, ys.max() + pad)
        ax.set_aspect("equal", adjustable="box"); ax.set_title(title); ax.set_xlabel("X [m]"); ax.set_ylabel("Y [m]"); ax.legend(fontsize=7)
    fig.suptitle("%s: horizontal trajectories, corrected models (gravity-aligned frame, initial heading 0; circle = start, square = end; estimated displacement)" % records[rec], fontsize=9)
    imgs[(rec, "A")] = save(fig, rec, "FigA_trajectories")
    # Fig B: speed
    fig, axes = plt.subplots(1, 3, figsize=(18, 3.8))
    for ax, (key, title) in zip(axes, [models[1], models[2], models[3]]):
        for c, col, lab in CAL:
            d = load(rec, key, c)
            sp = np.hypot(d["vx"], d["vy"]) if key == "ACC1" else np.sqrt(d["vx"] ** 2 + d["vy"] ** 2 + d["vz"] ** 2)
            ax.plot(d["time_s"], sp, color=col, lw=1.0, label=lab)
        ax.set_yscale("symlog", linthresh=1.0); ax.set_title(title + (" horizontal speed" if key == "ACC1" else " 3D speed")); ax.set_xlabel("Time [s]"); ax.set_ylabel("Speed [m/s] (symlog)"); ax.legend(fontsize=7)
    fig.suptitle("%s: speed vs time (2D-CV speed is the fixed 1 m/s assumption)" % records[rec], fontsize=9)
    imgs[(rec, "B")] = save(fig, rec, "FigB_speed")
    # Fig C: heading
    fig, axes = plt.subplots(1, 3, figsize=(18, 3.8))
    for ax, (key, title) in zip(axes, [models[0], models[2], models[3]]):
        for c, col, lab in CAL:
            d = load(rec, key, c)
            ax.plot(d["time_s"], np.degrees(d["heading_rad"] - d["heading_rad"].iloc[0]), color=col, lw=1.0, label=lab)
        ax.set_title(title + " heading"); ax.set_xlabel("Time [s]"); ax.set_ylabel("Heading change (unwrapped) [deg]"); ax.legend(fontsize=7)
    fig.suptitle("%s: heading vs time (INS_A heading = device quaternion yaw; it does not depend on A1)" % records[rec], fontsize=9)
    imgs[(rec, "C")] = save(fig, rec, "FigC_heading")
    # Fig D: vertical position
    fig, axes = plt.subplots(1, 2, figsize=(12, 3.8))
    for ax, (key, title) in zip(axes, [models[2], models[3]]):
        for c, col, lab in CAL:
            d = load(rec, key, c)
            ax.plot(d["time_s"], d["z"], color=col, lw=1.0, label=lab)
        ax.set_yscale("symlog", linthresh=1.0); ax.set_title(title + " z"); ax.set_xlabel("Time [s]"); ax.set_ylabel("z [m] (symlog; no reference height)"); ax.legend(fontsize=7)
    fig.suptitle("%s: vertical position, gravity-aligned frame" % records[rec], fontsize=9)
    imgs[(rec, "D")] = save(fig, rec, "FigD_vertical")


def row(rec, key, c, col):
    r = met[(met.record == rec) & (met.key == key) & (met.calibration == c)]
    return float(r[col].iloc[0])


def md(df):
    return "| " + " | ".join(df.columns) + " |\n|" + "---|" * len(df.columns) + "\n" + "\n".join("| " + " | ".join(str(v) for v in r) + " |" for r in df.values)


tab = []
for rec in records:
    for c in ["raw", "A1"]:
        tab.append([rec, c,
                    "%.1f (was %.1f)" % (row(rec, "CV1", c, "total_heading_change_deg"), row(rec, "CV0", c, "total_heading_change_deg")),
                    "%.0f (was %.0f)" % (row(rec, "ACC1", c, "horizontal_end_m"), row(rec, "ACC0", c, "horizontal_end_m")),
                    "%.1f (was %.1f)" % (row(rec, "ACC1", c, "median_walking_speed_mps"), row(rec, "ACC0", c, "median_walking_speed_mps")),
                    "%.0f (was %.0f)" % (row(rec, "INS1", c, "horizontal_end_m"), row(rec, "INS0", c, "horizontal_end_m")),
                    "%.1f (was %.1f)" % (row(rec, "INS1", c, "vertical_end_m"), row(rec, "INS0", c, "vertical_end_m")),
                    "%.0f" % row(rec, "INS_A", c, "horizontal_end_m"), "%.1f" % row(rec, "INS_A", c, "vertical_end_m")])
tab = pd.DataFrame(tab, columns=["record", "calib", "2D-CV heading change [deg]: CV1 (was CV0)", "2D-ACC horizontal end [m]: ACC1 (was ACC0)", "2D-ACC median speed [m/s]",
                                 "3D-INS horizontal end [m]: INS1 (was INS0)", "3D-INS vertical end [m]: INS1 (was INS0)", "INS_A horizontal end [m]", "INS_A vertical end [m]"])
tab.to_csv(f"{out}/baseline_corrected_table.csv", index=False)
T = ["# Corrected models as the new baseline (D2 + Group4, raw and A1-calibrated)\n",
     "These are the **new baseline**: the modified 2D and 3D models, run with the same code and the same rules on D2 and on the three Group4 bags (Group4 treated as the same device as Group14, so the A1 parameters are applied unchanged; raw runs are shown next to them). The original models (CV0, ACC0, INS0) appear only in brackets as the \"before\" value. Raw = orange, A1-calibrated = blue.\n",
     "| New baseline | What it is | Change versus the original |\n|---|---|---|\n"
     "| 2D-CV (CV1) | heading rate = vertical component of the angular velocity, attitude tracked from the gyro; fixed 1 m/s kept as an explicit assumption | original used body gz only (wrong when the device is tilted) |\n"
     "| 2D-ACC (ACC1) | per-sample attitude (device quaternion) rotates the specific force, gravity is removed, horizontal part integrated (same computation as the X/Y of INS_A) | original used body ax, ay directly with gravity and tilt ignored |\n"
     "| 3D-INS (INS1) | gyro-only attitude, initial tilt from the start rest candidate of the same data (else first quaternion) | original took the tilt of the first device quaternion |\n"
     "| 3D-INS aided (INS_A), shown beside INS1 | device attitude every sample | uses the device quaternion (an internal fusion output, not truth) |\n",
     "No independent reference trajectory exists: end distances are estimated displacements, not localisation errors; no ATE/RPE; the route is not assumed closed; initial velocity 0 is an assumption. Details, all other versions (ZUPT, retrospective, device time, extra gyro bias), tests and the A-D classification of fixes and limits are in `../comparison/README.md`.\n",
     "## Summary table (corrected baseline, with the original in brackets)\n", md(tab) + "\n"]
full = pd.read_csv("results/comparison/metrics_full.csv")
cmp_ = pd.read_csv("results/comparison/calibration_comparison_full.csv")
sel = full[full.key.isin(["CV1", "ACC1", "INS1", "INS_A"])].copy()
mt = sel[["record", "key", "calibration", "D_xy_m", "heading_closure_deg", "total_heading_change_deg", "D_z_m", "static_velocity_RMSE_mps", "static_horizontal_drift_m"]].copy()
for c_ in ["D_xy_m", "heading_closure_deg", "total_heading_change_deg", "static_velocity_RMSE_mps", "static_horizontal_drift_m"]:
    mt[c_] = pd.to_numeric(mt[c_], errors="coerce").round(2)
mt["D_z_m"] = mt["D_z_m"].apply(lambda v: round(float(v), 2) if str(v).replace(".", "", 1).replace("-", "", 1).isdigit() else v)
mt.columns = ["record", "model", "calib", "D_xy [m]", "heading closure [deg]", "total heading change [deg]", "D_z [m]", "rest-candidate speed RMSE [m/s]", "rest-candidate horizontal drift [m]"]
red = cmp_[(cmp_.metric == "D_xy_m") & cmp_.key.isin(["CV1", "ACC1", "INS1", "INS_A"])][["record", "key", "raw", "A1", "absolute_reduction (raw - A1; negative = worse with A1)"]].copy()
for c_ in ["raw", "A1", "absolute_reduction (raw - A1; negative = worse with A1)"]:
    red[c_] = red[c_].astype(float).round(1)
red.columns = ["record", "model", "D_xy raw [m]", "D_xy A1 [m]", "raw - A1 [m] (negative = worse with A1)"]
T.append("## Metrics of the assignment plan (corrected baseline)\n")
T.append("Computed for every version of every record in `../comparison/metrics_full.csv` (120 rows) and `../comparison/calibration_comparison_full.csv` (raw vs A1, 480 rows). "
         "D_xy, heading closure and D_z are **estimated end-point displacements**, not closure errors: route closure and equal start/end heading and height are unconfirmed. "
         "Turn RMSE is N/A (no confirmed turns; no turn reference). Rest-candidate metrics use the IMU-only rest candidates (hypothesis, unconfirmed); for the 2D-CV the rest speed is the fixed 1 m/s by assumption, not a calibration failure. "
         "improvement_percent is N/A everywhere because the references are unconfirmed; absolute differences keep their sign (negative = worse with A1). No ATE/RPE.\n")
T.append(md(mt) + "\n")
T.append("### Calibration comparison: D_xy, raw minus A1\n")
T.append(md(red) + "\n")
for rec in records:
    T.append(f"## {records[rec]}\n")
    for n in "ABCD":
        T.append(f'<img src="{imgs[(rec, n)]}" width="1000">\n')
open(f"{out}/README.md", "w").write("\n".join(T))
print("ok", len(imgs), "figures")
