#!/usr/bin/env python
"""Row-by-row comparison: Python-rosbags extraction (imu_raw.csv) vs Docker/ROS extraction (imu_raw_docker.csv) vs
`rostopic echo -b -p` output; plus timestamp-jitter analysis. Writes results/docker_vs_rosbags/{compare.json,jitter.json,*.png}.
Usage: python scripts/compare_extractions.py   (run from the project root)"""
import json, numpy as np, pandas as pd
from pathlib import Path
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
P = Path('data/processed'); R = Path('results/docker_vs_rosbags'); R.mkdir(parents=True, exist_ok=True)
A, B = ['ax', 'ay', 'az'], ['gx', 'gy', 'gz']; V = A + B
rd = lambda p: pd.read_csv(p, dtype={'bag_time_ns': 'int64', 'header_stamp_ns': 'int64'}, engine='python')
py, dk = rd(P / 'imu_raw.csv'), rd(P / 'imu_raw_docker.csv')
ec = pd.read_csv(P / 'imu_rostopic_echo_p.csv', engine='python')
ec = ec.rename(columns={'%time': 'bag_time_ns', 'field.header.seq': 'seq', 'field.header.stamp': 'header_stamp_ns', 'field.header.frame_id': 'frame_id',
    'field.linear_acceleration.x': 'ax', 'field.linear_acceleration.y': 'ay', 'field.linear_acceleration.z': 'az',
    'field.angular_velocity.x': 'gx', 'field.angular_velocity.y': 'gy', 'field.angular_velocity.z': 'gz'})
txt = lambda p: open(p).read().splitlines()
def cmp(x, y, name):
    o = {'name': name, 'rows': [len(x), len(y)], 'same_row_count': len(x) == len(y)}
    n = min(len(x), len(y)); x, y = x.iloc[:n], y.iloc[:n]
    for c in ['bag_time_ns', 'header_stamp_ns', 'seq']: o[c + '_all_equal'] = bool((x[c].values == y[c].values).all())
    o['frame_id_all_equal'] = bool((x.frame_id.values == y.frame_id.values).all())
    o['first_header_stamp_ns'] = [int(x.header_stamp_ns.iloc[0]), int(y.header_stamp_ns.iloc[0])]
    o['last_header_stamp_ns'] = [int(x.header_stamp_ns.iloc[-1]), int(y.header_stamp_ns.iloc[-1])]
    o['first_bag_time_ns'] = [int(x.bag_time_ns.iloc[0]), int(y.bag_time_ns.iloc[0])]
    o['last_bag_time_ns'] = [int(x.bag_time_ns.iloc[-1]), int(y.bag_time_ns.iloc[-1])]
    o['values_bitwise_equal'] = {c: bool((x[c].values == y[c].values).all()) for c in V}
    o['max_abs_diff'] = {c: float(np.abs(x[c].values - y[c].values).max()) for c in V}
    o['same_order'] = bool((np.diff(x.header_stamp_ns.values) > 0).all() and (np.diff(y.header_stamp_ns.values) > 0).all() and (x.seq.values == y.seq.values).all())
    return o
out = {'rosbags_vs_docker_api': cmp(py, dk, 'imu_raw.csv vs imu_raw_docker.csv'),
       'rosbags_vs_rostopic_echo': cmp(py, ec, 'imu_raw.csv vs rostopic echo -b -p'),
       'text_identical_imu_raw_vs_docker': txt(P / 'imu_raw.csv') == txt(P / 'imu_raw_docker.csv'),
       'rel_time_s_equal_text': bool((py.rel_time_s.values == dk.rel_time_s.values).all())}
for nm, d in [('rosbags', py), ('docker', dk)]:
    out[f'{nm}_nan'] = int(d[V].isna().sum().sum()); out[f'{nm}_dup_header_stamp'] = int(d.header_stamp_ns.duplicated().sum())
    out[f'{nm}_dup_bag_time'] = int(d.bag_time_ns.duplicated().sum())
    dh = np.diff(d.header_stamp_ns.values) * 1e-9
    out[f'{nm}_dt_header_s'] = {'mean': dh.mean(), 'std': dh.std(), 'min': dh.min(), 'max': dh.max(), 'rate_hz': (len(d) - 1) / (d.header_stamp_ns.iloc[-1] - d.header_stamp_ns.iloc[0]) * 1e9}
json.dump(out, open(R / 'compare.json', 'w'), indent=1, default=float)
# ---- jitter ----
d = dk; ref = pd.read_csv(P / 'Group_14__202611301638.46/imu_time_ref.csv')
th, tb = d.header_stamp_ns.values.astype(np.int64), d.bag_time_ns.values.astype(np.int64)
dh, db = np.diff(th) * 1e-3, np.diff(tb) * 1e-3          # microseconds
lat = (tb - th) * 1e-3
st = lambda x: {k: float(f(x)) for k, f in [('mean', np.mean), ('std', np.std), ('min', np.min), ('p1', lambda v: np.percentile(v, 1)), ('median', np.median), ('p99', lambda v: np.percentile(v, 99)), ('max', np.max)]}
m = d[['header_stamp_ns', 'bag_time_ns']].merge(ref[['header_stamp_ns', 'time_ref_ns']], on='header_stamp_ns', how='inner')  # /imu/time_ref has 1 message fewer
tr = m.time_ref_ns.values.astype(np.int64); dr = np.diff(tr) * 1e-3; th_m = m.header_stamp_ns.values.astype(np.int64)
J = {'dt_header_us': st(dh), 'dt_bag_us': st(db), 'bag_minus_header_latency_us': st(lat),
     'corr_dt_header_vs_dt_bag': float(np.corrcoef(dh, db)[0, 1]),
     'std_of_dt_difference_header_minus_bag_us': float(np.std(dh - db)),
     'dt_header_frac_outside_9_11ms': float(np.mean((dh < 9000) | (dh > 11000))),
     'dt_bag_frac_outside_9_11ms': float(np.mean((db < 9000) | (db > 11000))),
     'lag1_autocorr_of_dt_header_dev': float(np.corrcoef(dh[:-1] - dh.mean(), dh[1:] - dh.mean())[0, 1]),
     'device_time_ref_dt_us': st(dr), 'device_time_ref_unique_dt_us': {str(k): int(v) for k, v in zip(*np.unique(np.round(dr), return_counts=True))},
     'device_time_ref_n': int(len(tr)), 'imu_data_msgs_without_matching_time_ref_header': int(len(d) - len(m)), 'time_ref_msgs': int(len(ref)),
     'seq_contiguous_imu_data': bool((np.diff(d.seq.values) == 1).all()),
     'header_minus_device_clock_drift_us_total': float(((th_m - tr)[-1] - (th_m - tr)[0]) * 1e-3),
     'header_minus_device_clock_residual_std_us_after_linear_fit': float(np.std((th_m - tr) * 1e-3 - np.polyval(np.polyfit(np.arange(len(th_m)), (th_m - tr) * 1e-3, 1), np.arange(len(th_m)))))}
json.dump(J, open(R / 'jitter.json', 'w'), indent=1)
fig, ax = plt.subplots(2, 2, figsize=(11, 7))
ax[0, 0].hist(dh / 1e3, bins=120, alpha=.6, label='header stamp'); ax[0, 0].hist(db / 1e3, bins=120, alpha=.6, label='bag record time'); ax[0, 0].set_xlabel('dt [ms]'); ax[0, 0].set_yscale('log'); ax[0, 0].legend(); ax[0, 0].set_title('sample interval histogram')
ax[0, 1].plot(dh[:600] / 1e3, lw=.7, label='header'); ax[0, 1].plot(db[:600] / 1e3, lw=.7, label='bag'); ax[0, 1].plot(dr[:600] / 1e3, lw=.7, label='device time_ref'); ax[0, 1].set_xlabel('sample #'); ax[0, 1].set_ylabel('dt [ms]'); ax[0, 1].legend(); ax[0, 1].set_title('first 600 intervals')
ax[1, 0].scatter(dh / 1e3, db / 1e3, s=2, alpha=.3); ax[1, 0].set_xlabel('dt header [ms]'); ax[1, 0].set_ylabel('dt bag [ms]'); ax[1, 0].set_title(f'corr = {J["corr_dt_header_vs_dt_bag"]:.3f}')
ax[1, 1].plot(lat / 1e3, lw=.4); ax[1, 1].set_xlabel('sample #'); ax[1, 1].set_ylabel('bag time - header stamp [ms]'); ax[1, 1].set_title('recording latency')
fig.tight_layout(); fig.savefig(R / 'jitter_header_vs_bag.png', dpi=110)
print(json.dumps(out, indent=1, default=float)); print(json.dumps(J, indent=1))
