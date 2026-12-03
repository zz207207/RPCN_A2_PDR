#!/usr/bin/env python
"""Quality check + raw plots for one extracted IMU folder. Usage: python scripts/qc_imu.py <processed_dir> <results_dir>
Reads imu_raw.csv only; does not modify data. Writes qc.json and imu_raw_overview.png.
Static-phase heuristic (assumption, thresholds are ours): 1 s windows; static if gyro-norm mean < 0.05 rad/s and accel-norm std < 0.1 m/s^2."""
import sys, json
from pathlib import Path
import numpy as np, pandas as pd
import matplotlib; matplotlib.use('Agg')
import matplotlib.pyplot as plt

src, dst = Path(sys.argv[1]), Path(sys.argv[2]); dst.mkdir(parents=True, exist_ok=True)
d = pd.read_csv(src / 'imu_raw.csv', dtype={'bag_time_ns': 'int64', 'header_stamp_ns': 'int64'})
ax = ['ax', 'ay', 'az']; gx = ['gx', 'gy', 'gz']
dt = np.diff(d.header_stamp_ns.values) * 1e-9
dtb = np.diff(d.bag_time_ns.values) * 1e-9
med = float(np.median(dt))
q = {'folder': src.name, 'n_samples': int(len(d)), 'duration_s': float((d.header_stamp_ns.iloc[-1] - d.header_stamp_ns.iloc[0]) * 1e-9),
     'mean_rate_hz': float((len(d) - 1) / ((d.header_stamp_ns.iloc[-1] - d.header_stamp_ns.iloc[0]) * 1e-9)),
     'dt_header': {'mean': float(dt.mean()), 'std': float(dt.std()), 'min': float(dt.min()), 'max': float(dt.max()), 'median': med},
     'dt_bag_record': {'mean': float(dtb.mean()), 'std': float(dtb.std()), 'min': float(dtb.min()), 'max': float(dtb.max())},
     'header_minus_bag_time_s': {'mean': float((d.bag_time_ns - d.header_stamp_ns).mean() * 1e-9), 'min': float((d.bag_time_ns - d.header_stamp_ns).min() * 1e-9), 'max': float((d.bag_time_ns - d.header_stamp_ns).max() * 1e-9)},
     'nan_count': int(d[ax + gx].isna().sum().sum()), 'duplicate_header_stamps': int(d.header_stamp_ns.duplicated().sum()),
     'non_monotonic_header_stamps': int((dt <= 0).sum()), 'dt_gt_1.5x_median': int((dt > 1.5 * med).sum()), 'dt_gt_3x_median': int((dt > 3 * med).sum()),
     'largest_gaps_s': [float(x) for x in np.sort(dt)[-5:][::-1]],
     'seq_first_last': [int(d.seq.iloc[0]), int(d.seq.iloc[-1])], 'seq_gaps': int((np.diff(d.seq.values) != 1).sum()),
     'frame_id': sorted(d.frame_id.unique().tolist()),
     'stats': {c: {'mean': float(d[c].mean()), 'std': float(d[c].std()), 'min': float(d[c].min()), 'max': float(d[c].max())} for c in ax + gx}}
a = d[ax].values; g = d[gx].values; an = np.linalg.norm(a, axis=1); gn = np.linalg.norm(g, axis=1)
q['accel_norm'] = {'mean': float(an.mean()), 'std': float(an.std()), 'min': float(an.min()), 'max': float(an.max())}
q['gyro_norm'] = {'mean': float(gn.mean()), 'std': float(gn.std()), 'min': float(gn.min()), 'max': float(gn.max())}
t = (d.header_stamp_ns.values - d.header_stamp_ns.values[0]) * 1e-9
win = np.floor(t).astype(int); static = []
for w in range(win.max() + 1):
    m = win == w
    static.append(bool(m.sum() > 10 and gn[m].mean() < 0.05 and an[m].std() < 0.1))
static = np.array(static)
def run(x):
    n = 0
    for v in x:
        if v: n += 1
        else: break
    return n
q['static_heuristic'] = {'n_windows_1s': int(len(static)), 'n_static_windows': int(static.sum()), 'leading_static_s': run(static), 'trailing_static_s': run(static[::-1])}
json.dump(q, open(dst / 'qc.json', 'w'), indent=1)
fig, axs = plt.subplots(4, 1, figsize=(11, 10), sharex=True)
for i, c in enumerate(ax): axs[0].plot(t, a[:, i], lw=.5, label=c)
axs[0].plot(t, an, 'k', lw=.5, label='|a|'); axs[0].set_ylabel('accel [m/s$^2$] (assumed ROS unit)'); axs[0].legend(ncol=4, loc='upper right')
for i, c in enumerate(gx): axs[1].plot(t, g[:, i], lw=.5, label=c)
axs[1].set_ylabel('gyro [rad/s] (assumed ROS unit)'); axs[1].legend(ncol=3, loc='upper right')
axs[2].plot(t, an, lw=.5); axs[2].set_ylabel('|a| [m/s$^2$]')
axs[3].plot(t, gn, lw=.5); axs[3].set_ylabel('|w| [rad/s]'); axs[3].set_xlabel('time since first sample [s] (header stamp)')
for k in range(len(static)):
    if static[k]:
        for s in axs: s.axvspan(k, k + 1, color='0.85', zorder=0)
fig.suptitle(f'{src.name}: raw /imu/data (grey = static-heuristic windows)'); fig.tight_layout()
fig.savefig(dst / 'imu_raw_overview.png', dpi=110)
print(src.name, q['n_samples'], round(q['duration_s'], 1), round(q['mean_rate_hz'], 2), q['static_heuristic'])
