# Unified before/after comparison figures and tables from results/<record>/ (written by run_record.py).
# Colours: original = grey, corrected = blue, diagnostic / aided / constraint-assisted = orange. Line style dashed = original.
# All numbers are estimated displacements; no ground truth exists (no ATE/RPE, no accuracy claim).
import os, sys
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

GREY, BLUE, ORANGE = "#444444", "#0072B2", "#E69F00"
plt.rcParams.update({"figure.facecolor": "white", "axes.facecolor": "white", "font.size": 8, "axes.grid": True, "grid.color": "#dddddd", "grid.linewidth": 0.5})
records = ["D2", "G4_1613", "G4_1616", "G4_1620"]
DPI = 130


def load(rec, key, calib):
    p = f"results/{rec}/traj/{key}_{calib}.csv"
    return pd.read_csv(p) if os.path.exists(p) else None


def calibs_of(rec):
    return ["raw", "A1"] if rec == "D2" else ["raw"]


def cal_title(c):
    return "raw" if c == "raw" else "A1-calibrated"


def save(fig, rec, name):
    d = f"results/comparison/{rec}"
    os.makedirs(d, exist_ok=True)
    fig.savefig(f"{d}/{name}.png", dpi=DPI, bbox_inches="tight")
    plt.close(fig)
    return f"{rec}/{name}.png"


def traj_fig(rec, name, title, layers, zoom=False):
    # layers: list of (key, label, colour, linestyle). Same axis limits for all layers of a panel (set by the largest, or by the last when zoom).
    cs = calibs_of(rec)
    fig, axes = plt.subplots(1, len(cs), figsize=(6 * len(cs), 6), squeeze=False)
    for ax, c in zip(axes[0], cs):
        xs, ys = [], []
        for key, lab, col, ls in layers:
            d = load(rec, key, c)
            if d is None:
                continue
            ax.plot(d["x"], d["y"], color=col, ls=ls, lw=1.1, label="%s (end %.0f m)" % (lab, np.hypot(d["x"].iloc[-1], d["y"].iloc[-1])))
            ax.plot(d["x"].iloc[0], d["y"].iloc[0], "o", color=col, mfc="white", mew=1.4, ms=6)
            ax.plot(d["x"].iloc[-1], d["y"].iloc[-1], "s", color=col, ms=6)
            if not zoom or key == layers[-1][0]:
                xs.append(d["x"]); ys.append(d["y"])
        if xs:
            xs, ys = pd.concat(xs), pd.concat(ys)
            pad = 0.06 * max(xs.max() - xs.min(), ys.max() - ys.min(), 1.0)
            ax.set_xlim(xs.min() - pad, xs.max() + pad); ax.set_ylim(ys.min() - pad, ys.max() + pad)
        ax.set_aspect("equal", adjustable="box"); ax.set_title(cal_title(c)); ax.set_xlabel("X [m] (gravity-aligned, initial heading 0)"); ax.set_ylabel("Y [m]")
        ax.legend(fontsize=7, loc="best")
    fig.suptitle("%s %s  (circle = start, square = end; estimated displacement, no ground truth)" % (rec, title), fontsize=9)
    return save(fig, rec, name)


def series_fig(rec, name, title, layers, column, ylabel, symlog=False, fn=None):
    cs = calibs_of(rec)
    fig, axes = plt.subplots(1, len(cs), figsize=(6.5 * len(cs), 3.8), squeeze=False)
    for ax, c in zip(axes[0], cs):
        for key, lab, col, ls in layers:
            d = load(rec, key, c)
            if d is None:
                continue
            y = fn(d) if fn else d[column]
            ax.plot(d["time_s"], y, color=col, ls=ls, lw=1.0, label=lab)
        if symlog:
            ax.set_yscale("symlog", linthresh=1.0)
        ax.set_title(cal_title(c)); ax.set_xlabel("Time since first IMU sample [s]"); ax.set_ylabel(ylabel); ax.legend(fontsize=7)
        for s, e in WINDOWS.get(rec, []):
            ax.axvspan(s, e, color=GREY, alpha=0.12, lw=0)
    fig.suptitle("%s %s  (grey bands = IMU-only rest candidates, unconfirmed)" % (rec, title), fontsize=9)
    return save(fig, rec, name)


speed_h = lambda d: np.hypot(d["vx"], d["vy"])
speed_3 = lambda d: np.sqrt(d["vx"] ** 2 + d["vy"] ** 2 + d["vz"] ** 2)
heading_deg = lambda d: np.degrees(d["heading_rad"] - d["heading_rad"].iloc[0])
WINDOWS = {}
for rec in records:
    w = pd.read_csv(f"results/{rec}/windows.csv")
    WINDOWS[rec] = list(zip(w[w["rule"].str.startswith("strict")]["start_s"], w[w["rule"].str.startswith("strict")]["end_s"]))

O, C, D = ("original", GREY, "--"), ("corrected", BLUE, "-"), None
figs = {}
for rec in records:
    f = {}
    f["Fig01"] = traj_fig(rec, "Fig01_2D-CV_trajectories", "2D-CV: original (body gz) vs tilt-aware heading vs device-yaw heading",
                          [("CV0", "CV0 original", GREY, "--"), ("CV1", "CV1 tilt-aware (corrected)", BLUE, "-"), ("CVd", "CVd device yaw (aided)", ORANGE, "-")])
    f["Fig02"] = series_fig(rec, "Fig02_2D-CV_heading", "2D-CV heading (unwrapped)", [("CV0", "CV0 original", GREY, "--"), ("CV1", "CV1 tilt-aware (corrected)", BLUE, "-"), ("CVd", "CVd device yaw (aided)", ORANGE, "-")],
                            None, "Heading change [deg]", fn=heading_deg)
    f["Fig03"] = traj_fig(rec, "Fig03_2D-ACC_trajectories", "2D-ACC: original vs tilt-compensated (device attitude)",
                          [("ACC0", "ACC0 original", GREY, "--"), ("ACC1", "ACC1 tilt-compensated (corrected)", BLUE, "-")])
    f["Fig04"] = traj_fig(rec, "Fig04_2D-ACC_trajectories_zoom", "2D-ACC tilt-compensated (zoom; same ACC0 layer drawn, axes follow ACC1)",
                          [("ACC0", "ACC0 original", GREY, "--"), ("ACC1", "ACC1 tilt-compensated (corrected)", BLUE, "-")], zoom=True)
    f["Fig05"] = series_fig(rec, "Fig05_2D-ACC_speed", "2D-ACC horizontal speed", [("ACC0", "ACC0 original", GREY, "--"), ("ACC1", "ACC1 tilt-compensated (corrected)", BLUE, "-")],
                            None, "Horizontal speed [m/s] (symlog)", symlog=True, fn=speed_h)
    f["Fig06"] = traj_fig(rec, "Fig06_3D-INS_trajectories", "3D-INS gyro-only: original vs window initial tilt vs + static-window gyro bias (extra calibration)",
                          [("INS0", "INS0 original", GREY, "--"), ("INS1", "INS1 start-candidate tilt (corrected)", BLUE, "-"), ("INS1g", "INS1g + static gyro bias (extra calibration)", ORANGE, "-")])
    f["Fig07"] = series_fig(rec, "Fig07_3D-INS_speed", "3D-INS gyro-only 3D speed", [("INS0", "INS0 original", GREY, "--"), ("INS1", "INS1 corrected", BLUE, "-"), ("INS1g", "INS1g extra calibration", ORANGE, "-")],
                            None, "3D speed [m/s] (symlog)", symlog=True, fn=speed_3)
    f["Fig08"] = series_fig(rec, "Fig08_3D-INS_heading", "3D-INS heading (unwrapped)", [("INS0", "INS0 original", GREY, "--"), ("INS1", "INS1 corrected", BLUE, "-"), ("INS_A", "INS_A device attitude (aided)", ORANGE, "-")],
                            None, "Heading change [deg]", fn=heading_deg)
    f["Fig09"] = series_fig(rec, "Fig09_3D-INS_vertical_position", "3D-INS vertical position z (no reference height)", [("INS0", "INS0 original", GREY, "--"), ("INS1", "INS1 corrected", BLUE, "-"), ("INS_A", "INS_A device attitude (aided)", ORANGE, "-")],
                            "z", "z [m] (symlog)", symlog=True)
    f["Fig10"] = traj_fig(rec, "Fig10_layers_trajectories", "layered: device attitude (INS_A), + ZUPT (INS_Z), + retrospective (INS_R, hypothesis); axes cover all three layers",
                          [("INS_A", "INS_A device attitude", GREY, "--"), ("INS_Z", "INS_Z + ZUPT (IMU candidates)", BLUE, "-"), ("INS_R", "INS_R + retrospective constant residual", ORANGE, "-")])
    f["Fig11"] = series_fig(rec, "Fig11_layers_speed", "layered 3D speed", [("INS_A", "INS_A device attitude", GREY, "--"), ("INS_Z", "INS_Z + ZUPT", BLUE, "-"), ("INS_R", "INS_R retrospective", ORANGE, "-")],
                            None, "3D speed [m/s]", fn=speed_3)
    # Fig12: attitude consistency of gyro-only versions vs device attitude
    td = pd.read_csv(f"results/{rec}/tilt_difference_timeseries.csv")
    cs = calibs_of(rec)
    fig, axes = plt.subplots(1, len(cs), figsize=(6.5 * len(cs), 3.8), squeeze=False)
    for ax, c in zip(axes[0], cs):
        for key, lab, col, ls in [("INS0", "INS0 original", GREY, "--"), ("INS1", "INS1 corrected", BLUE, "-"), ("INS1g", "INS1g extra calibration", ORANGE, "-")]:
            if f"tilt_diff_{key}_{c}_deg" in td:
                ax.plot(td["time_s"], td[f"tilt_diff_{key}_{c}_deg"], color=col, ls=ls, lw=1.0, label=lab)
        ax.set_title(cal_title(c)); ax.set_xlabel("Time since first IMU sample [s]"); ax.set_ylabel("Tilt difference to device attitude [deg]"); ax.legend(fontsize=7)
    fig.suptitle("%s Fig12: consistency of gyro-only attitude with the device attitude (difference between two estimates, not an error to truth)" % rec, fontsize=9)
    f["Fig12"] = save(fig, rec, "Fig12_attitude_consistency")
    # Fig13: sensitivity of the 3D gyro-only result
    sens = pd.read_csv(f"results/{rec}/sensitivity.csv")
    g3 = sens[sens["family"] == "3D gyro-only"].copy()
    g3["case"] = g3["calibration"] + " | " + g3["initial tilt"] + " | bias: " + g3["gyro bias"] + " | " + g3["variant"]
    fig, ax = plt.subplots(figsize=(9, 0.32 * len(g3) + 1.2))
    ax.barh(g3["case"], g3["horizontal_end_m"], color=BLUE)
    ax.set_xlabel("Horizontal end displacement [m] (estimated)"); ax.invert_yaxis(); ax.grid(axis="y", alpha=0)
    fig.suptitle("%s Fig13: sensitivity of the 3D gyro-only result to initial tilt, gyro bias and time base" % rec, fontsize=9)
    f["Fig13"] = save(fig, rec, "Fig13_sensitivity")
    figs[rec] = f

# ---------------- overview table ----------------
m = pd.concat([pd.read_csv(f"results/{r}/metrics.csv") for r in records])
cols = ["record", "key", "family", "label", "calibration", "constrained", "horizontal_end_m", "vertical_end_m", "total_heading_change_deg", "median_walking_speed_mps",
        "max_speed_mps", "tilt_diff_vs_device_mean_deg", "tilt_diff_vs_device_end_deg"]
m[cols].round(3).to_csv("results/comparison/overview_table.csv", index=False)


def md_table(df):
    return "| " + " | ".join(df.columns) + " |\n|" + "---|" * len(df.columns) + "\n" + "\n".join("| " + " | ".join(str(x) for x in r) + " |" for r in df.values)


def rec_table(rec, keys):
    d = m[(m["record"] == rec) & (m["key"].isin(keys))].copy()
    d["order"] = d["key"].map({k: i for i, k in enumerate(keys)})
    d = d.sort_values(["calibration", "order"])
    out = d[["key", "label", "calibration", "horizontal_end_m", "vertical_end_m", "total_heading_change_deg", "median_walking_speed_mps", "tilt_diff_vs_device_mean_deg"]].copy()
    out.columns = ["ID", "version", "calib", "horiz. end [m]", "vert. end [m]", "heading change [deg]", "median speed [m/s]", "mean tilt diff to device [deg]"]
    return md_table(out.round(2).fillna("-"))


def img(rec, name, w=900):
    return f'<img src="{figs[rec][name]}" width="{w}">'


L = []
L.append("# Before/after comparison: three motion models, raw and A1-calibrated (IMU only)\n")
L.append("""Scope: IMU acceleration, angular velocity, device time and the `/imu/data` orientation quaternion only. No video or image data is used. Rest detection uses the IMU alone and gives **rest candidates**, never confirmed facts. There is **no independent reference trajectory**: end distances are *estimated displacements*, not localisation errors; no ATE/RPE is reported; a smoother-looking path, a smaller end distance or a zero velocity enforced by a constraint is not evidence of accuracy. The route is not assumed closed, square, or to start and end with equal heading/height. 2D models keep their prescribed simplification (original version kept) and a corrected version is listed next to it. Initial velocity 0 and the fixed 1 m/s of 2D-CV are assumptions.

Units: metres, seconds, degrees; coordinates are gravity-aligned with the initial horizontal forward direction as X (initial heading 0). Start = circle, end = square. Plots of the same model share axes between before and after; extra zoom figures are separate.

## Versions (what changed, and what the inputs/assumptions are)
| ID | Model | Category | Definition | Input / assumption change vs original |
|---|---|---|---|---|
| CV0 | 2D-CV | original | psi += gz dt; speed 1 m/s | gyro z only |
| CV1 | 2D-CV | **corrected** | psi += (R omega)_z dt, R tracked by gyro integration from the initial tilt | all 3 gyro axes + initial tilt (start candidate accel mean; else first quaternion) |
| CVd | 2D-CV | aided (diagnostic) | heading from device quaternion yaw | uses the device orientation (internal fusion output, not truth) |
| CV2 | 2D-CV | constraint-assisted (hypothesis) | CV1 with speed 0 inside IMU rest candidates | assumes the candidates are real stops |
| ACC0 | 2D-ACC | original | body ax, ay rotated by psi(gz), no gravity or tilt handling | - |
| ACC1 | 2D-ACC | **corrected** | X/Y of a_w = R(q) f + g (device attitude per sample), integrated | needs the device quaternion; **same computation as INS_A, horizontal part** |
| ACCg | 2D-ACC | diagnostic | same with gyro-only attitude (= X/Y of INS1) | gyro-only attitude |
| INS0 | 3D-INS | original | gyro-only attitude, initial tilt from first quaternion | - |
| INS1 | 3D-INS | **corrected** | gyro-only, initial tilt from the start rest candidate (strict, else loose; else first quaternion) | initial-tilt rule |
| INS1g | 3D-INS | extra calibration (separate label) | INS1 minus the mean gyro of all strict IMU rest candidates of the record | estimated from this record's candidates, not A1; the A1 case is "A1 + residual" |
| INS_A | 3D-INS | aided | device attitude for every sample | uses the device quaternion |
| INS_Z | 3D-INS | constraint-assisted (hypothesis) | INS_A + zero-velocity reset in strict IMU rest candidates | assumes candidates are rest |
| INS_R | 3D-INS | constraint-assisted (hypothesis) | INS_A with a constant world-frame residual acceleration estimated from the end-candidate velocity (v=0 there, v(0)=0) | end velocity constraint is used by construction, so the zero end velocity is NOT a validation; the horizontal constant-residual assumption was contradicted earlier in D2 |
| INS0_T, INS_A_T | 3D-INS | time base | same as INS0 / INS_A with dt from `/imu/time_ref` (device clock) | device time |

A1 parameters are applied to D2 (the Group14 device) only. For Group4 the device identity is not recorded, so A1 is not applied and only raw runs exist ("A1-calibrated: not applicable").
""")
for rec in ["D2"]:
    L.append(f"## D2 (Group14, bag _202611301638.46; 16367 samples, 163.7 s)\n")
    L.append("### 2D-CV\n" + rec_table(rec, ["CV0", "CV1", "CVd", "CV2"]) + "\n")
    L.append(img(rec, "Fig01") + "\n\n" + img(rec, "Fig02") + "\n")
    L.append("### 2D-ACC\n" + rec_table(rec, ["ACC0", "ACC1", "ACCg"]) + "\n")
    L.append(img(rec, "Fig03") + "\n\n" + img(rec, "Fig04") + "\n\n" + img(rec, "Fig05") + "\n")
    L.append("### 3D-INS (gyro-only versions)\n" + rec_table(rec, ["INS0", "INS1", "INS1g", "INS0_T"]) + "\n")
    L.append(img(rec, "Fig06") + "\n\n" + img(rec, "Fig07") + "\n\n" + img(rec, "Fig08") + "\n\n" + img(rec, "Fig09") + "\n")
    L.append("### Layered comparison: aided, ZUPT, retrospective\n" + rec_table(rec, ["INS_A", "INS_A_T", "INS_Z", "INS_R"]) + "\n")
    L.append(img(rec, "Fig10") + "\n\n" + img(rec, "Fig11") + "\n")
    L.append("### Diagnostics\n" + img(rec, "Fig12") + "\n\n" + img(rec, "Fig13") + "\n")
    for nm, title in [("windows", "IMU rest candidates"), ("init_tilt", "Initial tilt"), ("rest_window_residuals", "Residuals in the candidates (gyro mean after calibration, accel residual R(q)f+g, quaternion-vs-accel tilt)"),
                      ("gyro_residual_bias", "Gyro mean in the candidates"), ("time_base", "Time base")]:
        L.append(f"**{title}** (`results/{rec}/{nm}.csv`)\n\n" + md_table(pd.read_csv(f"results/{rec}/{nm}.csv").round(4)) + "\n")
open("results/comparison/_d2_part.md", "w").write("\n".join(L))
# Group4 sections
G = []
G.append("## Group4 (SURFdrive `group 4`, 3 bags; A1 not applied, raw only)\n")
G.append("Same code, same rules (thresholds not re-tuned). Device identity of Group4 is not recorded, so A1 is not applied; the extra static-window gyro bias (INS1g) is the only calibration-like version.\n")
for rec in ["G4_1613", "G4_1616", "G4_1620"]:
    G.append(f"### {rec}\n")
    G.append("IMU rest candidates (strict rule):\n\n" + md_table(pd.read_csv(f"results/{rec}/windows.csv").query("rule.str.startswith('strict')")[["start_s", "end_s", "duration_s", "position"]]) + "\n")
    G.append(rec_table(rec, ["CV0", "CV1", "CVd", "CV2", "ACC0", "ACC1", "INS0", "INS1", "INS1g", "INS_A", "INS_Z", "INS_R"]) + "\n")
    for n in ["Fig01", "Fig03", "Fig06", "Fig10", "Fig12"]:
        G.append(img(rec, n, 700))
    G.append("\n")
open("results/comparison/_g4_part.md", "w").write("\n".join(G))
print("figures:", sum(len(v) for v in figs.values()))
