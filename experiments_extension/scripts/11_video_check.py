# Start/end check: raw IMU signals next to video frame-motion and frames (D2).
# Facts = what the sensors recorded. Inferences are written separately in results/D2_video/SUMMARY_video.md.
# Video times are relative to the first IMU header stamp (same-clock assumption, latency unknown).
import glob
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.image as mpimg

out = "results/D2_video"
ORANGE, BLUE, GREY = "#E69F00", "#0072B2", "#444444"
plt.rcParams.update({"figure.facecolor": "white", "axes.facecolor": "white", "font.size": 9, "axes.grid": True,
                     "grid.color": "#dddddd", "grid.linewidth": 0.5})
raw = pd.read_csv("data/D2/imu_raw.csv")
t = raw["time_s"].to_numpy()
acc = raw[["ax", "ay", "az"]].to_numpy()
gyr = raw[["gx", "gy", "gz"]].to_numpy()
acc_norm = np.linalg.norm(acc, axis=1)
gyr_norm = np.linalg.norm(gyr, axis=1)
vid = pd.read_csv(f"{out}/video_motion.csv")
vt, vm = vid["t_rel_first_imu_s"].to_numpy(), vid["mean_abs_frame_diff"].to_numpy()

# ---------------- table of window statistics ----------------
frames = {float(f.split("_t")[1][:-4]): f for f in sorted(glob.glob(f"{out}/frames/frame_*.png"))}
def gray(path):
    return mpimg.imread(path)[::2, ::2].mean(axis=2) * 255
def nearest(ts):
    k = min(frames, key=lambda x: abs(x - ts))
    return k, frames[k]
ref_t, ref_path = nearest(5.0)
ref = gray(ref_path)
rows = []
for name, lo, hi in [("start 0-4 s", 0.0, 4.0), ("start 4-6 s", 4.0, 6.0), ("walking 10-150 s", 10.0, 150.0),
                     ("end 150-156 s", 150.0, 156.0), ("end 157-163 s", 157.0, 163.0)]:
    m = (t >= lo) & (t < hi)
    v = (vt >= lo) & (vt < hi)
    rows.append([name, acc_norm[m].std(), gyr_norm[m].mean(), np.nanmedian(vm[v]), np.nanpercentile(vm[v], 90), v.sum()])
stat = pd.DataFrame(rows, columns=["window", "std_acc_norm_mps2 (raw)", "mean_gyro_norm_radps (raw)", "video_frame_diff_median",
                                   "video_frame_diff_p90", "n_video_frames"])
stat.to_csv(f"{out}/start_end_window_stats.csv", index=False)
print(stat.round(3).to_string())
sim = []
for ts in [1.29, 3.03, 8.0, 153.0, 157.0, 161.0, 163.0]:
    k, p = nearest(ts)
    sim.append([k, np.abs(gray(p) - ref).mean()])
sim = pd.DataFrame(sim, columns=["frame_time_s", "mean_abs_diff_to_frame_at_%.2fs" % ref_t])
sim.to_csv(f"{out}/frame_similarity_to_start_frame.csv", index=False)
print(sim.round(1).to_string())

# ---------------- Figure 13: IMU + video motion, start and end ----------------
fig, axes = plt.subplots(4, 2, figsize=(14, 9), sharex="col")
for col, (lo, hi, title) in enumerate([(0, 12, "start (0-12 s)"), (148, 163.7, "end (148-163.7 s)")]):
    m = (t >= lo) & (t <= hi)
    for i, (nm, c) in enumerate(zip(["ax", "ay", "az"], [ORANGE, BLUE, GREY])):
        axes[0, col].plot(t[m], acc[m, i], lw=0.6, color=c, label=nm)
    axes[1, col].plot(t[m], acc_norm[m], lw=0.6, color=GREY)
    axes[1, col].axhline(9.81255, color=ORANGE, ls="--", lw=0.8)
    axes[2, col].plot(t[m], gyr_norm[m], lw=0.6, color=BLUE)
    v = (vt >= lo) & (vt <= hi)
    axes[3, col].plot(vt[v], vm[v], "o-", ms=3, lw=0.8, color=GREY)
    axes[0, col].set_title(title)
    axes[3, col].set_xlabel("Time since first IMU sample [s]")
axes[0, 0].set_ylabel("Acceleration [m/s$^2$]"); axes[0, 0].legend(ncol=3, fontsize=8)
axes[1, 0].set_ylabel("|a| [m/s$^2$]"); axes[2, 0].set_ylabel("|$\\omega$| [rad/s]")
axes[3, 0].set_ylabel("Video: mean |frame diff|")
fig.suptitle("D2 Fig 13: raw IMU and video motion at start and end (dashed = g). Video time assumes the same clock as the IMU.")
fig.savefig(f"{out}/Fig13_start_end_imu_video.png", dpi=300, bbox_inches="tight"); fig.savefig(f"{out}/Fig13_start_end_imu_video.pdf", bbox_inches="tight"); plt.close(fig)

# ---------------- Figure 14: frames ----------------
sel = [1.3, 3.0, 5.0, 8.0, 153.0, 157.0, 161.0, 163.0]
fig, axes = plt.subplots(2, 4, figsize=(16, 5))
for ax, ts in zip(axes.ravel(), sel):
    k, p = nearest(ts)
    ax.imshow(mpimg.imread(p)); ax.set_title("t = %.2f s" % k, fontsize=9); ax.axis("off"); ax.grid(False)
fig.suptitle("D2 Fig 14: front camera frames at start and end (first-IMU-sample time base)")
fig.tight_layout()
fig.savefig(f"{out}/Fig14_video_frames.png", dpi=150, bbox_inches="tight"); fig.savefig(f"{out}/Fig14_video_frames.pdf", bbox_inches="tight"); plt.close(fig)
print("saved")
