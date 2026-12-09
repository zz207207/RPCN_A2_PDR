# Step 5: plots. Colours: raw = orange, calibrated = blue, other = dark grey.
# Part A (Figure 7, raw IMU signals) is drawn first, before evaluation intervals are chosen.
# Part B (Figures 1-6) is drawn only when the trajectory files from 03_integrate_imu.py exist.
import os
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

dataset = "D2"
out_dir = f"results/{dataset}"
os.makedirs(out_dir, exist_ok=True)
ORANGE, BLUE, GREY = "#E69F00", "#0072B2", "#444444"

plt.rcParams.update({"figure.facecolor": "white", "axes.facecolor": "white", "font.family": "sans-serif",
                     "font.size": 9, "axes.grid": True, "grid.color": "#dddddd", "grid.linewidth": 0.5})


def save(fig, name):
    fig.savefig(f"{out_dir}/{name}.png", dpi=300, bbox_inches="tight")
    fig.savefig(f"{out_dir}/{name}.pdf", bbox_inches="tight")
    plt.close(fig)


# ---------------- Figure 7: raw IMU signals ----------------
raw = pd.read_csv(f"data/{dataset}/imu_raw.csv")
t = raw["time_s"].to_numpy()
acc = raw[["ax", "ay", "az"]].to_numpy()
gyr = raw[["gx", "gy", "gz"]].to_numpy()

fig, axes = plt.subplots(5, 1, figsize=(10, 11), sharex=True)
for i, name in enumerate(["ax", "ay", "az"]):
    axes[0].plot(t, acc[:, i], lw=0.5, label=name)
axes[0].set_ylabel("Acceleration [m/s$^2$]")
for i, name in enumerate(["gx", "gy", "gz"]):
    axes[1].plot(t, gyr[:, i], lw=0.5, label=name)
axes[1].set_ylabel("Angular velocity [rad/s]")
axes[2].plot(t, np.linalg.norm(acc, axis=1), lw=0.5, color=GREY)
axes[2].axhline(9.81255, color=ORANGE, lw=0.8, ls="--", label="g = 9.81255")
axes[2].set_ylabel("|a| [m/s$^2$]")
axes[3].plot(t, np.linalg.norm(gyr, axis=1), lw=0.5, color=GREY)
axes[3].set_ylabel("|$\\omega$| [rad/s]")
axes[4].plot(t, np.degrees(gyr[:, 2]), lw=0.5, color=BLUE)
axes[4].set_ylabel("gz [deg/s]")
axes[4].set_xlabel("Time since first IMU sample [s]")
for a in axes[:3]:
    a.legend(loc="upper right", ncol=3, fontsize=8)
fig.suptitle(f"{dataset}: raw IMU signals (/imu/data, uncalibrated)")
save(fig, "Fig7_raw_imu_signals")
print("Figure 7 saved")

# ---------------- Part B: only if trajectories exist ----------------
if not os.path.exists(f"{out_dir}/E1_2D_CV_raw.csv"):
    print("no trajectory files yet - stopping after Figure 7")
    raise SystemExit

# ---------------- load trajectories ----------------
names = {"2D-CV": ("E1_2D_CV_raw", "E2_2D_CV_calibrated"),
         "2D-ACC": ("E3_2D_ACC_raw", "E4_2D_ACC_calibrated"),
         "3D-INS": ("E5_3D_INS_raw", "E6_3D_INS_calibrated")}
models = ["2D-CV", "2D-ACC", "3D-INS"]
traj = {}
for m in models:
    traj[m] = {"raw": pd.read_csv(f"{out_dir}/{names[m][0]}.csv"),
               "cal": pd.read_csv(f"{out_dir}/{names[m][1]}.csv")}
intervals = pd.read_csv("data/evaluation_intervals.csv")
intervals = intervals[intervals["dataset"] == dataset]


def xy_columns(model, first_frame):
    # 3D in first IMU frame uses x_first/y_first (may be tilted); everything else uses x/y
    if model == "3D-INS" and first_frame:
        return "x_first", "y_first"
    return "x", "y"


def plot_xy(ax, df, xc, yc, color, label):
    ax.plot(df[xc], df[yc], color=color, lw=1.0, label=label)
    ax.plot(df[xc].iloc[0], df[yc].iloc[0], "o", color=color, ms=7, mfc="white", mew=1.5)   # start: open circle
    ax.plot(df[xc].iloc[-1], df[yc].iloc[-1], "s", color=color, ms=7)                        # end: filled square


def dist(df, xc, yc):
    return np.hypot(df[xc].iloc[-1] - df[xc].iloc[0], df[yc].iloc[-1] - df[yc].iloc[0])


def xy_figure(kinds, first_frame, title, fname):
    # kinds: list of "raw"/"cal" drawn in every subplot. Raw and calibrated of one model share axis limits.
    fig, axes = plt.subplots(1, 3, figsize=(15, 5))
    for ax, m in zip(axes, models):
        xc, yc = xy_columns(m, first_frame)
        allx = np.concatenate([traj[m][k][xc] for k in ["raw", "cal"]])
        ally = np.concatenate([traj[m][k][yc] for k in ["raw", "cal"]])
        text = ""
        for kind in kinds:
            color = ORANGE if kind == "raw" else BLUE
            plot_xy(ax, traj[m][kind], xc, yc, color, "raw" if kind == "raw" else "calibrated")
            text += "%s start-end: %.1f m\n" % ("raw" if kind == "raw" else "cal", dist(traj[m][kind], xc, yc))
        pad = 0.05 * max(allx.max() - allx.min(), ally.max() - ally.min())
        ax.set_xlim(allx.min() - pad, allx.max() + pad)
        ax.set_ylim(ally.min() - pad, ally.max() + pad)
        ax.set_aspect("equal", adjustable="box")
        ax.text(0.02, 0.98, text.strip(), transform=ax.transAxes, va="top", fontsize=8)
        frame = "first-frame X-Y projection" if (m == "3D-INS" and first_frame) else "horizontal X-Y"
        ax.set_title("(%s) %s, %s" % ("abc"[models.index(m)], m, frame))
        ax.set_xlabel("X [m]")
        ax.set_ylabel("Y [m]")
        ax.legend(loc="lower right", fontsize=8)
    fig.suptitle(title)
    save(fig, fname)


note = ("3D-INS panel: first IMU frame is tilted (initial roll/pitch != 0), so its X-Y plane is not exactly horizontal; "
        "distances there are not horizontal closure distances.")
xy_figure(["cal"], True, "%s Fig 1: calibrated trajectories. %s" % (dataset, note), "Fig1_calibrated_trajectories")
xy_figure(["raw"], True, "%s Fig 2: uncalibrated trajectories. %s" % (dataset, note), "Fig2_uncalibrated_trajectories")
xy_figure(["raw", "cal"], False, "%s Fig 3: raw vs calibrated, common gravity-aligned horizontal reference direction" % dataset,
          "Fig3_direct_comparison")


# ---------------- helpers for time plots ----------------
def mark_intervals(ax):
    for _, r in intervals.iterrows():
        confirmed = str(r["confirmed"]).lower() == "true"
        if confirmed:
            ax.axvspan(r["start_s"], r["end_s"], color=GREY, alpha=0.35, lw=0)
        else:   # unconfirmed candidate: hatched, very light - not a known reference
            ax.axvspan(r["start_s"], r["end_s"], facecolor="none", edgecolor=GREY, hatch="///", alpha=0.35, lw=0)


def time_figure(columns_fn, ylabel, title, fname, show_intervals):
    fig, axes = plt.subplots(3, 1, figsize=(11, 10), sharex=True)
    for ax, m in zip(axes, models):
        for kind, color, label in [("raw", ORANGE, "raw"), ("cal", BLUE, "calibrated")]:
            df = traj[m][kind]
            ax.plot(df["time_s"], columns_fn(df), color=color, lw=1.0, label=label)
        if show_intervals:
            mark_intervals(ax)
        ax.set_ylabel(ylabel)
        ax.set_title("(%s) %s" % ("abc"[models.index(m)], m), loc="left")
        ax.legend(loc="upper right", fontsize=8)
    axes[-1].set_xlabel("Time since first IMU sample [s]")
    if show_intervals:
        fig.text(0.01, 0.005, "Hatched = UNCONFIRMED candidate turn/stationary intervals (from raw IMU only, not ground truth); "
                 "solid grey = confirmed.", fontsize=8)
    fig.suptitle(title)
    save(fig, fname)


time_figure(lambda df: np.degrees(df["heading_rad"]), "Heading (unwrapped) [deg]",
            "%s Fig 4: heading vs time" % dataset, "Fig4_heading_vs_time", True)
time_figure(lambda df: np.sqrt(df["vx"] ** 2 + df["vy"] ** 2 + (df["vz"].fillna(0)) ** 2), "Speed [m/s]",
            "%s Fig 5: speed vs time (2D models: horizontal speed; 3D-INS: 3D speed)" % dataset, "Fig5_speed_vs_time", True)

# Figure 6: 3D only, z in gravity-aligned frame
fig, ax = plt.subplots(figsize=(9, 4))
ax.plot(traj["3D-INS"]["raw"]["time_s"], traj["3D-INS"]["raw"]["z"], color=ORANGE, lw=1.0, label="raw")
ax.plot(traj["3D-INS"]["cal"]["time_s"], traj["3D-INS"]["cal"]["z"], color=BLUE, lw=1.0, label="calibrated")
ax.set_xlabel("Time since first IMU sample [s]")
ax.set_ylabel("z, gravity-aligned frame [m]")
ax.set_title("%s Fig 6: 3D-INS vertical position (estimated, not a reference)" % dataset)
ax.legend()
save(fig, "Fig6_vertical_position_vs_time")
print("Figures 1-6 saved")
