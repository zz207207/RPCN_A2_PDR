# Comparison of baseline (gyro-integrated attitude), attitude-aided, and attitude-aided + ZUPT for D2.
# All numbers are estimated displacements / differences between estimates. No ground truth exists: no ATE, no RPE,
# no "accuracy". Route closure, equal start/end heading and equal height are NOT confirmed.
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

dataset = "D2"
ext = f"results/{dataset}_attitude_aided"
ORANGE, BLUE, GREY = "#E69F00", "#0072B2", "#444444"
plt.rcParams.update({"figure.facecolor": "white", "axes.facecolor": "white", "font.size": 9, "axes.grid": True,
                     "grid.color": "#dddddd", "grid.linewidth": 0.5})

runs = [("E3 2D-ACC raw", f"results/{dataset}/E3_2D_ACC_raw.csv", "baseline"),
        ("E4 2D-ACC calibrated", f"results/{dataset}/E4_2D_ACC_calibrated.csv", "baseline"),
        ("E5 3D-INS raw", f"results/{dataset}/E5_3D_INS_raw.csv", "baseline"),
        ("E6 3D-INS calibrated", f"results/{dataset}/E6_3D_INS_calibrated.csv", "baseline"),
        ("A1 attitude-aided raw", f"{ext}/A1_ATT_raw.csv", "aided"),
        ("A2 attitude-aided calibrated", f"{ext}/A2_ATT_calibrated.csv", "aided"),
        ("Z1 aided + ZUPT raw", f"{ext}/Z1_ATT_ZUPT_raw.csv", "zupt"),
        ("Z2 aided + ZUPT calibrated", f"{ext}/Z2_ATT_ZUPT_calibrated.csv", "zupt")]
data = {name: pd.read_csv(path) for name, path, _ in runs}
cands = pd.read_csv(f"data/stationary_candidates_{dataset}.csv")
t_c1 = cands["start_s"].iloc[0]                 # start of the (only) quiet candidate near the end

# ---------------- table ----------------
rows = []
for name, path, group in runs:
    d = data[name]
    t = d["time_s"].to_numpy()
    speed_h = np.hypot(d["vx"], d["vy"]).to_numpy()
    k = int(np.argmin(np.abs(t - t_c1)))
    z = d["z"].to_numpy()
    rows.append({"run": name, "group": group,
                 "horizontal_end_displacement_m": np.hypot(d["x"].iloc[-1] - d["x"].iloc[0], d["y"].iloc[-1] - d["y"].iloc[0]),
                 "vertical_end_displacement_m": abs(z[-1] - z[0]) if np.isfinite(z[-1]) else np.nan,
                 "horizontal_displacement_at_C1_start_m": np.hypot(d["x"].iloc[k] - d["x"].iloc[0], d["y"].iloc[k] - d["y"].iloc[0]),
                 "horizontal_speed_at_C1_start_mps": speed_h[k],
                 "max_horizontal_speed_mps": speed_h.max(),
                 "total_heading_change_deg": np.degrees(d["heading_rad"].iloc[-1] - d["heading_rad"].iloc[0])})
table = pd.DataFrame(rows)
table.to_csv(f"{ext}/comparison_extended.csv", index=False)
pd.set_option("display.width", 250); pd.set_option("display.max_columns", 20)
print(table.round(2).to_string())
print("C1 start (quiet candidate, unconfirmed): %.1f s. Speeds there are meaningful as velocity error ONLY if the device is really at rest." % t_c1)

# ---------------- drift budget: what a constant acceleration residual would do over the whole run ----------------
# residual = R f + g in quiet windows (mean, horizontal and vertical), then 0.5 * b * T^2. Analytic scale, not a reconstruction.
raw = pd.read_csv(f"data/{dataset}/imu_raw.csv")
cal = pd.read_csv(f"data/{dataset}/imu_calibrated.csv")
ros = pd.read_csv(f"data/{dataset}/imu_ros.csv")
import importlib
att = importlib.import_module("06_attitude_aided")
_, _, R_seq = att.device_attitude(ros)
R_mat = R_seq.as_matrix()
t_all = raw["time_s"].to_numpy()
T_total = t_all[-1]
g_vec = np.array([0.0, 0.0, -9.81255])
budget = []
windows = [("start 0-3 s (not a detected candidate)", 0.0, 3.0), ("C1 %.1f-%.1f s" % (cands["start_s"].iloc[0], cands["end_s"].iloc[0]),
                                                                     cands["start_s"].iloc[0], cands["end_s"].iloc[0])]
for label, lo, hi in windows:
    m = (t_all >= lo) & (t_all <= hi)
    for kind, d in [("raw", raw), ("calibrated", cal)]:
        res = np.einsum("nij,nj->ni", R_mat[m], d[["ax", "ay", "az"]].to_numpy()[m]).mean(axis=0) + g_vec
        b_h = np.hypot(res[0], res[1])
        budget.append([label, kind, b_h, res[2], 0.5 * b_h * T_total ** 2, 0.5 * abs(res[2]) * T_total ** 2,
                       np.degrees(np.arcsin(min(b_h / 9.81255, 1.0)))])
budget = pd.DataFrame(budget, columns=["window", "accel", "horizontal_residual_mps2", "vertical_residual_mps2",
                                       "0.5*b_h*T^2_m", "0.5*b_v*T^2_m", "equivalent_tilt_error_deg"])
budget.to_csv(f"{ext}/drift_budget_residual_acceleration.csv", index=False)
print("T = %.1f s" % T_total)
print(budget.round(3).to_string())


def save(fig, name):
    fig.savefig(f"{ext}/{name}.png", dpi=300, bbox_inches="tight")
    fig.savefig(f"{ext}/{name}.pdf", bbox_inches="tight")
    plt.close(fig)


# ---------------- Figure 8: stationary detection ----------------
acc_norm = np.linalg.norm(raw[["ax", "ay", "az"]].to_numpy(), axis=1)
gyr_norm = np.linalg.norm(raw[["gx", "gy", "gz"]].to_numpy(), axis=1)
a_std = pd.Series(acc_norm).rolling(100, center=True, min_periods=100).std()
w_mean = pd.Series(gyr_norm).rolling(100, center=True, min_periods=100).mean()
fig, axes = plt.subplots(2, 1, figsize=(11, 6), sharex=True)
axes[0].plot(t_all, a_std, color=GREY, lw=0.8)
axes[0].axhline(0.20, color=ORANGE, ls="--", lw=1.0, label="A_STD = 0.20 m/s$^2$")
axes[0].set_ylabel("1 s std of |a| [m/s$^2$]")
axes[1].plot(t_all, w_mean, color=GREY, lw=0.8)
axes[1].axhline(0.08, color=ORANGE, ls="--", lw=1.0, label="W_MEAN = 0.08 rad/s")
axes[1].set_ylabel("1 s mean of |$\\omega$| [rad/s]")
axes[1].set_xlabel("Time since first IMU sample [s]")
ei = pd.read_csv("data/evaluation_intervals.csv")
for ax in axes:
    for _, r in cands.iterrows():
        ax.axvspan(r["start_s"], r["end_s"], color=BLUE, alpha=0.25, lw=0, label="detected quiet candidate (unconfirmed)" if r.name == 0 else None)
    for _, r in ei[(ei["dataset"] == dataset) & (ei["event_type"] == "stationary")].iterrows():
        ax.axvspan(r["start_s"], r["end_s"], facecolor="none", edgecolor=GREY, hatch="///", alpha=0.4, lw=0)
    ax.legend(loc="upper right", fontsize=8)
fig.suptitle("D2 Fig 8: stationary candidates from RAW IMU (blue). Hatched = earlier manual candidates S1/S2, unconfirmed. Quiet IMU != proven zero velocity.", fontsize=9)
save(fig, "Fig8_stationary_detection")

# ---------------- Figures 9-11: trajectories, speed, z ----------------
groups = [("baseline", "(a) baseline 3D-INS (gyro-integrated attitude, E5/E6)", ("E5 3D-INS raw", "E6 3D-INS calibrated")),
          ("aided", "(b) device attitude (A1/A2)", ("A1 attitude-aided raw", "A2 attitude-aided calibrated")),
          ("zupt", "(c) device attitude + ZUPT (Z1/Z2)", ("Z1 aided + ZUPT raw", "Z2 aided + ZUPT calibrated"))]
fig, axes = plt.subplots(1, 3, figsize=(15, 5))
for ax, (_, title, (n_raw, n_cal)) in zip(axes, groups):
    xs, ys = [], []
    for n, c, lab in [(n_raw, ORANGE, "raw"), (n_cal, BLUE, "calibrated")]:
        d = data[n]
        ax.plot(d["x"], d["y"], color=c, lw=1.0, label="%s (end %.0f m)" % (lab, np.hypot(d["x"].iloc[-1], d["y"].iloc[-1])))
        ax.plot(d["x"].iloc[0], d["y"].iloc[0], "o", color=c, mfc="white", mew=1.5, ms=7)
        ax.plot(d["x"].iloc[-1], d["y"].iloc[-1], "s", color=c, ms=7)
        xs.append(d["x"]); ys.append(d["y"])
    xs, ys = pd.concat(xs), pd.concat(ys)
    pad = 0.05 * max(xs.max() - xs.min(), ys.max() - ys.min())
    ax.set_xlim(xs.min() - pad, xs.max() + pad); ax.set_ylim(ys.min() - pad, ys.max() + pad)
    ax.set_aspect("equal", adjustable="box")
    ax.set_title(title, fontsize=9); ax.set_xlabel("X [m]"); ax.set_ylabel("Y [m]")
    ax.legend(loc="lower right", fontsize=8)
fig.suptitle("D2 Fig 9: horizontal trajectories, gravity-aligned frame, initial heading = 0 (circle = start, square = end; panels have different scales; end distance = estimated displacement)")
save(fig, "Fig9_trajectory_comparison")

fig, axes = plt.subplots(3, 1, figsize=(11, 9), sharex=True)
for ax, (_, title, (n_raw, n_cal)) in zip(axes, groups):
    for n, c, lab in [(n_raw, ORANGE, "raw"), (n_cal, BLUE, "calibrated")]:
        d = data[n]
        ax.plot(d["time_s"], np.sqrt(d["vx"] ** 2 + d["vy"] ** 2 + d["vz"] ** 2), color=c, lw=1.0, label=lab)
    for _, r in cands.iterrows():
        ax.axvspan(r["start_s"], r["end_s"], color=GREY, alpha=0.2, lw=0)
    ax.set_title(title, fontsize=9, loc="left"); ax.set_ylabel("3D speed [m/s]"); ax.legend(loc="upper left", fontsize=8)
axes[-1].set_xlabel("Time since first IMU sample [s]")
fig.suptitle("D2 Fig 10: speed vs time (grey = unconfirmed quiet candidate, ZUPT window in panel c)")
save(fig, "Fig10_speed_comparison")

fig, ax = plt.subplots(figsize=(9, 4))
for n, c, ls, lab in [("E5 3D-INS raw", ORANGE, ":", "baseline raw"), ("E6 3D-INS calibrated", BLUE, ":", "baseline calibrated"),
                      ("A1 attitude-aided raw", ORANGE, "-", "aided raw"), ("A2 attitude-aided calibrated", BLUE, "-", "aided calibrated")]:
    ax.plot(data[n]["time_s"], data[n]["z"], color=c, ls=ls, lw=1.0, label=lab)
ax.set_xlabel("Time since first IMU sample [s]"); ax.set_ylabel("z, gravity-aligned frame [m]")
ax.set_title("D2 Fig 11: estimated vertical position (no reference; the route has no known height profile)")
ax.legend(fontsize=8)
save(fig, "Fig11_vertical_position_comparison")

diff = pd.read_csv(f"{ext}/attitude_difference_gyro_vs_device.csv")
fig, axes = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
axes[0].plot(diff["time_s"], diff["tilt_diff_raw_deg"], color=ORANGE, lw=1.0, label="raw gyro")
axes[0].plot(diff["time_s"], diff["tilt_diff_cal_deg"], color=BLUE, lw=1.0, label="calibrated gyro")
axes[0].set_ylabel("Tilt difference to device attitude [deg]")
axes[1].plot(diff["time_s"], diff["heading_diff_raw_deg"], color=ORANGE, lw=1.0, label="raw gyro")
axes[1].plot(diff["time_s"], diff["heading_diff_cal_deg"], color=BLUE, lw=1.0, label="calibrated gyro")
axes[1].set_ylabel("Heading difference to device yaw [deg]"); axes[1].set_xlabel("Time since first IMU sample [s]")
for ax in axes:
    ax.legend(fontsize=8)
fig.suptitle("D2 Fig 12: gyro-integrated attitude minus device attitude (difference between two estimates, not an error to truth)", fontsize=9)
save(fig, "Fig12_attitude_difference")
print("figures saved")
