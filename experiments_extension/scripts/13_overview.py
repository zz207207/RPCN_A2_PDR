# One overview of: original baseline (gyro attitude, E5/E6), device-attitude version (A1/A2), retrospective constant-bias version (R1/R2).
# Everything is an estimate; no ground truth, no closure assumed. R1/R2 use the explicit assumptions listed in 12_retrospective_bias.py.
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

dataset = "D2"
rd = f"results/{dataset}_retrospective"
ORANGE, BLUE, GREY = "#E69F00", "#0072B2", "#444444"
plt.rcParams.update({"figure.facecolor": "white", "axes.facecolor": "white", "font.size": 9, "axes.grid": True,
                     "grid.color": "#dddddd", "grid.linewidth": 0.5})
load = pd.read_csv
runs = {"E5": load(f"results/{dataset}/E5_3D_INS_raw.csv"), "E6": load(f"results/{dataset}/E6_3D_INS_calibrated.csv"),
        "A1": load(f"results/{dataset}_attitude_aided/A1_ATT_raw.csv"), "A2": load(f"results/{dataset}_attitude_aided/A2_ATT_calibrated.csv"),
        "R1": load(f"{rd}/R1_RETRO_raw.csv"), "R2": load(f"{rd}/R2_RETRO_calibrated.csv"),
        "S1": load(f"{rd}/S1_RETRO_body_raw.csv"), "S2": load(f"{rd}/S2_RETRO_body_calibrated.csv")}
labels = {"E5": "3D-INS raw", "E6": "3D-INS calibrated", "A1": "device attitude, raw", "A2": "device attitude, calibrated",
          "R1": "retrospective, raw", "R2": "retrospective, calibrated", "S1": "body-frame bias, raw", "S2": "body-frame bias, calibrated"}
summary = load(f"{rd}/retro_summary.csv")
bw = {"raw": summary.loc[0, ["bw_x", "bw_y", "bw_z"]].to_numpy(float), "calibrated": summary.loc[1, ["bw_x", "bw_y", "bw_z"]].to_numpy(float)}
t = runs["A1"]["time_s"].to_numpy()
win = load(f"{rd}/bias_window_sensitivity.csv")
e0, e1 = win.loc[0, "start_s"], win.loc[0, "end_s"]


def speed3(d):
    return np.sqrt(d["vx"] ** 2 + d["vy"] ** 2 + d["vz"] ** 2)


# ---------------- overview table ----------------
rows = []
for k, d in runs.items():
    rows.append([k, labels[k], np.hypot(d["x"].iloc[-1], d["y"].iloc[-1]), abs(d["z"].iloc[-1]), speed3(d).max(),
                 speed3(d)[(t >= e0)].mean()])
tab = pd.DataFrame(rows, columns=["run", "description", "horizontal_end_displacement_m", "vertical_end_displacement_m",
                                  "max_3D_speed_mps", "mean_3D_speed_in_end_window_mps"])
tab.to_csv(f"{rd}/overview_table.csv", index=False)
print(tab.round(2).to_string())

# ---------------- Figure 15: overview ----------------
groups = [("(a) original: gyro-integrated attitude (E5/E6)", "E5", "E6"), ("(b) device attitude (A1/A2)", "A1", "A2"),
          ("(c) retrospective constant world-frame residual removed (R1/R2)", "R1", "R2")]
fig, axes = plt.subplots(3, 3, figsize=(17, 14))
for j, (title, kr, kc) in enumerate(groups):
    ax = axes[0, j]
    xs, ys = [], []
    for k, c, lab in [(kr, ORANGE, "raw"), (kc, BLUE, "calibrated")]:
        d = runs[k]
        ax.plot(d["x"], d["y"], color=c, lw=1.0, label="%s (end %.0f m)" % (lab, np.hypot(d["x"].iloc[-1], d["y"].iloc[-1])))
        ax.plot(d["x"].iloc[0], d["y"].iloc[0], "o", color=c, mfc="white", mew=1.5, ms=7)
        ax.plot(d["x"].iloc[-1], d["y"].iloc[-1], "s", color=c, ms=7)
        xs.append(d["x"]); ys.append(d["y"])
    xs, ys = pd.concat(xs), pd.concat(ys)
    pad = 0.06 * max(xs.max() - xs.min(), ys.max() - ys.min())
    ax.set_xlim(xs.min() - pad, xs.max() + pad); ax.set_ylim(ys.min() - pad, ys.max() + pad)
    ax.set_aspect("equal", adjustable="box"); ax.set_title(title, fontsize=9)
    ax.set_xlabel("X [m]"); ax.set_ylabel("Y [m]"); ax.legend(loc="best", fontsize=8)
    ax = axes[1, j]
    for k, c, lab in [(kr, ORANGE, "raw"), (kc, BLUE, "calibrated")]:
        ax.plot(t, speed3(runs[k]), color=c, lw=1.0, label=lab)
    ax.axvspan(e0, e1, color=GREY, alpha=0.2, lw=0, label="end window E (assumed at rest)")
    ax.set_yscale("symlog", linthresh=1.0); ax.set_ylabel("3D speed [m/s] (symlog)"); ax.set_xlabel("Time [s]")
    ax.legend(loc="upper left", fontsize=8)
# row 3: estimated correction
ax = axes[2, 0]
w = 0.35
for i, (kind, c) in enumerate([("raw", ORANGE), ("calibrated", BLUE)]):
    ax.bar(np.arange(3) + (i - 0.5) * w, bw[kind] * 1000, w, color=c, label=kind)
ax.set_xticks(range(3)); ax.set_xticklabels(["b_x", "b_y", "b_z"]); ax.set_ylabel("Estimated constant residual b [mm/s$^2$]")
ax.set_title("(d) estimated world-frame correction b (from end-window velocity)", fontsize=9); ax.legend(fontsize=8)
ax = axes[2, 1]
for kind, c, k in [("raw", ORANGE, "R1"), ("calibrated", BLUE, "R2")]:
    d = runs[k]
    ax.plot(t, np.hypot(d["corr_dvx"], d["corr_dvy"]), color=c, lw=1.0, ls="-", label="horizontal, " + kind)
    ax.plot(t, np.abs(d["corr_dvz"]), color=c, lw=1.0, ls=":", label="vertical, " + kind)
ax.axvspan(e0, e1, color=GREY, alpha=0.2, lw=0)
ax.set_xlabel("Time [s]"); ax.set_ylabel("Removed velocity b t [m/s]"); ax.set_title("(e) velocity correction over time", fontsize=9); ax.legend(fontsize=8)
ax = axes[2, 2]
for kind, c, ku, kr_ in [("raw", ORANGE, "A1", "R1"), ("calibrated", BLUE, "A2", "R2")]:
    du, dr = runs[ku], runs[kr_]
    ax.plot(t, np.hypot(du["x"], du["y"]), color=c, lw=1.0, ls="--", label="device attitude, " + kind)
    ax.plot(t, np.hypot(dr["x"], dr["y"]), color=c, lw=1.0, label="after correction, " + kind)
ax.set_xlabel("Time [s]"); ax.set_ylabel("Horizontal distance from start [m]")
ax.set_title("(f) position: removed part = dashed - solid (0.5 b t$^2$)", fontsize=9); ax.legend(fontsize=8)
fig.suptitle("D2 Fig 15: overview. Original vs device attitude vs retrospective correction. Estimated displacements only: no ground truth, "
             "closure unconfirmed; the correction assumes rest at start and end and a constant residual (see text).", fontsize=10)
fig.tight_layout(rect=(0, 0, 1, 0.97))
fig.savefig(f"{rd}/Fig15_overview.png", dpi=300, bbox_inches="tight"); fig.savefig(f"{rd}/Fig15_overview.pdf", bbox_inches="tight"); plt.close(fig)

# ---------------- Figure 16: is the residual constant? ----------------
st = load(f"{rd}/static_residual_vs_estimated_bias.csv")
fig, axes = plt.subplots(1, 3, figsize=(16, 5))
for ax, kind, c in [(axes[0], "raw", ORANGE), (axes[1], "calibrated", BLUE)]:
    sub = st[st["accel"] == kind]
    for _, r in sub.iterrows():
        lab = "start 0-3 s, measured at rest" if r["window (device assumed at rest)"].startswith("start") else "end window E, measured at rest"
        ax.arrow(0, 0, r["residual_x"], r["residual_y"], color=c if lab.startswith("end") else GREY, width=0.0008, head_width=0.006,
                 length_includes_head=True, label=lab)
    r0 = sub.iloc[0]
    ax.arrow(0, 0, r0["b_world_x"], r0["b_world_y"], color="k", width=0.0008, head_width=0.006, length_includes_head=True, ls="--",
             label="b estimated from end-window velocity (run average)")
    ax.set_xlabel("x [m/s$^2$]"); ax.set_ylabel("y [m/s$^2$]"); ax.set_aspect("equal", adjustable="datalim")
    ax.set_xlim(-0.12, 0.12); ax.set_ylim(-0.12, 0.12)
    ax.set_title("(%s) horizontal residual acceleration, %s" % ("ab"[["raw", "calibrated"].index(kind)], kind), fontsize=9); ax.legend(fontsize=7, loc="lower left")
d = runs["A2"]
ax = axes[2]
for i, (nm, c) in enumerate(zip(["vx", "vy", "vz"], [ORANGE, BLUE, GREY])):
    ax.plot(t, d[nm], color=c, lw=1.0, label=nm + " (uncorrected)")
    ax.plot(t, bw["calibrated"][i] * t, color=c, lw=1.0, ls="--", label=nm + " = b t")
ax.axvspan(e0, e1, color=GREY, alpha=0.2, lw=0)
ax.set_xlabel("Time [s]"); ax.set_ylabel("Velocity [m/s]"); ax.set_title("(c) device attitude, calibrated: velocity vs constant-b line", fontsize=9)
ax.legend(fontsize=7, ncol=2)
fig.suptitle("D2 Fig 16: constant-residual check. Residuals measured at rest differ between start and end and do not match the run-average b (horizontal).", fontsize=9)
fig.savefig(f"{rd}/Fig16_constant_residual_check.png", dpi=300, bbox_inches="tight"); fig.savefig(f"{rd}/Fig16_constant_residual_check.pdf", bbox_inches="tight"); plt.close(fig)
print("saved")
