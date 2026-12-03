#!/usr/bin/env python
"""Independent unit check of IMU gyro/accel (data-based part; source-code evidence is in results/unit_validation/).
Gyro: compare local integration of the raw gyro (header-stamp dt) under H_A (rad/s) and H_B (deg/s) with the relative rotation
given by the orientation quaternion of the SAME /imu/data messages (device-internal fusion in SI -> not an external ground truth,
but it does not pass through the driver's gyro field).  Full 3-D rotations are compared (no Z-only heading assumption).
Accel: static window |a| vs local g; /imu/data accel vs /imu/acceleration vs /filter/free_acceleration.
Usage (project root): python scripts/validate_units.py"""
import json, numpy as np, pandas as pd
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
P = 'data/processed'; B = P + '/Group_14__202611301638.46'; O = 'results/unit_validation'; G = 9.81255
raw = pd.read_csv(f'{P}/imu_raw.csv', dtype={'header_stamp_ns': 'int64', 'bag_time_ns': 'int64'})
q = pd.read_csv(f'{B}/imu_orientation.csv', dtype={'header_stamp_ns': 'int64'})
fq = pd.read_csv(f'{B}/filter_quaternion.csv', dtype={'header_stamp_ns': 'int64'})
assert (q.header_stamp_ns.values == raw.header_stamp_ns.values).all()
t = raw.header_stamp_ns.values * 1e-9; dt = np.diff(t)
W = raw[['gx', 'gy', 'gz']].values; A = raw[['ax', 'ay', 'az']].values
Q = q[['qx', 'qy', 'qz', 'qw']].values; out = {}
out['orientation'] = {'norm_min': float(np.linalg.norm(Q, axis=1).min()), 'norm_max': float(np.linalg.norm(Q, axis=1).max())}
m = fq.merge(q, on='header_stamp_ns', suffixes=('_f', '_i'))
out['orientation']['filter_quaternion_equals_imu_data_orientation'] = {'matched_rows': int(len(m)), 'max_abs_diff': float(np.abs(m[['qx_f', 'qy_f', 'qz_f', 'qw_f']].values - m[['qx_i', 'qy_i', 'qz_i', 'qw_i']].values).max())}
def qmat(q):   # (x,y,z,w) -> rotation matrices (N,3,3), body->world
    x, y, z, w = (q / np.linalg.norm(q, axis=1, keepdims=True)).T
    return np.stack([1 - 2 * (y*y + z*z), 2 * (x*y - z*w), 2 * (x*z + y*w), 2 * (x*y + z*w), 1 - 2 * (x*x + z*z), 2 * (y*z - x*w),
                     2 * (x*z - y*w), 2 * (y*z + x*w), 1 - 2 * (x*x + y*y)], 1).reshape(-1, 3, 3)
def expm(v):   # Rodrigues, v (3,)
    th = np.linalg.norm(v)
    if th < 1e-12: return np.eye(3)
    k = v / th; K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K
def angle(R): return float(np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1)))
R = qmat(Q)
Wm = 0.5 * (W[:-1] + W[1:])                              # trapezoid body-frame rate on each interval
steps = {'A': [expm(Wm[k] * dt[k]) for k in range(len(dt))], 'B': [expm(Wm[k] * dt[k] * np.pi / 180) for k in range(len(dt))],
         'A_nominal_dt': [expm(Wm[k] * 0.01) for k in range(len(dt))]}
def integrate(h, i, j):
    M = np.eye(3)
    for k in range(i, j): M = M @ steps[h][k]
    return M
def compare(i, j):
    Rq = R[i].T @ R[j]; aq = angle(Rq); r = {'q_angle_rad': aq, 'dur_s': float(t[j] - t[i])}
    for h in steps:
        Rg = integrate(h, i, j); r[f'gyro_angle_{h}'] = angle(Rg); r[f'resid_angle_{h}'] = angle(Rg.T @ Rq)   # angle between integrated and quaternion rotation
    return r
# 1) automatically found turning segments: smoothed |w| runs above 0.4 rad/s, padded 1 s (no assumption about their true angle)
wn = np.linalg.norm(W, axis=1); k = 50; sm = np.convolve(wn, np.ones(k) / k, 'same'); on = sm > 0.4
segs, i = [], 0
while i < len(on):
    if on[i]:
        j = i
        while j < len(on) and on[j]: j += 1
        segs.append((max(0, i - 100), min(len(on) - 1, j + 100))); i = j
    else: i += 1
merged = []
for s in segs:
    if merged and s[0] <= merged[-1][1]: merged[-1] = (merged[-1][0], max(s[1], merged[-1][1]))
    else: merged.append(s)
turns = [dict(start_s=float(t[a] - t[0]), end_s=float(t[b] - t[0]), **compare(a, b)) for a, b in merged]
out['turn_segments'] = turns
# 2) all 3 s windows with stride 1 s
rows = [compare(a, a + 300) | {'start_s': float(t[a] - t[0])} for a in range(0, len(t) - 301, 100)]
d = pd.DataFrame(rows); d = d[d.q_angle_rad > 0.3]
res = {}
for h in ('A', 'B', 'A_nominal_dt'):
    x, y = d.q_angle_rad.values, d[f'gyro_angle_{h}'].values
    res[h] = {'slope_through_origin_gyro_vs_quat': float((x * y).sum() / (x * x).sum()), 'median_ratio': float(np.median(y / x)),
              'median_resid_angle_rad': float(d[f'resid_angle_{h}'].median()), 'median_resid_over_quat_angle': float(np.median(d[f'resid_angle_{h}'] / x))}
out['windows_3s'] = {'n_windows_used(q_angle>0.3rad)': int(len(d)), 'quat_angle_rad_range': [float(d.q_angle_rad.min()), float(d.q_angle_rad.max())], 'by_hypothesis': res}
out['expected_ratio'] = {'A_rad_per_s': 1.0, 'B_deg_per_s': float(np.pi / 180)}
# accelerometer
sec = np.floor(t - t[0]).astype(int); an = np.linalg.norm(A, axis=1); gn = wn; sm_ = np.zeros(len(t), bool)
for s in range(sec.max() + 1):
    mm = sec == s
    if mm.sum() > 10 and gn[mm].mean() < 0.05 and an[mm].std() < 0.1: sm_ |= mm
acc = pd.read_csv(f'{B}/imu_acceleration_topic.csv', dtype={'header_stamp_ns': 'int64'}); fa = pd.read_csv(f'{B}/filter_free_acceleration.csv', dtype={'header_stamp_ns': 'int64'})
mm = raw[['header_stamp_ns', 'ax', 'ay', 'az']].merge(acc[['header_stamp_ns', 'ax', 'ay', 'az']], on='header_stamp_ns', suffixes=('', '_t'))
out['accel'] = {'imu_data_equals_imu_acceleration_topic': {'matched_rows': int(len(mm)), 'max_abs_diff': float(np.abs(mm[['ax', 'ay', 'az']].values - mm[['ax_t', 'ay_t', 'az_t']].values).max())}}
cal = pd.read_csv(f'{P}/imu_calibrated.csv'); Ac = cal[['ax', 'ay', 'az']].values
fm = raw[['header_stamp_ns']].assign(idx=np.arange(len(raw))).merge(fa, on='header_stamp_ns'); fs = fm.idx.map(lambda v: sm_[v]).values
fn = np.linalg.norm(fm[['fax', 'fay', 'faz']].values, axis=1)
out['accel']['static_window'] = {'samples': int(sm_.sum()), 'seconds': float(sm_.sum() / 100), 'start_s': float(t[sm_][0] - t[0]), 'end_s': float(t[sm_][-1] - t[0]),
    'norm_raw_mean': float(an[sm_].mean()), 'norm_raw_std': float(an[sm_].std()), 'norm_cal_mean': float(np.linalg.norm(Ac[sm_], axis=1).mean()),
    'local_g_A1': G, 'raw_minus_g': float(an[sm_].mean() - G), 'cal_minus_g': float(np.linalg.norm(Ac[sm_], axis=1).mean() - G),
    'norm_if_unit_were_g': float(an[sm_].mean() / G), 'mean_vector_raw': A[sm_].mean(0).tolist(),
    'free_acceleration_norm_mean_static': float(fn[fs].mean()), 'free_acceleration_norm_mean_dynamic': float(fn[~fs].mean())}
out['accel']['dynamic_norm_mean_raw'] = float(an[~sm_].mean())
json.dump(out, open(f'{O}/unit_validation.json', 'w'), indent=1)
fig, ax = plt.subplots(1, 2, figsize=(12, 5))
for h, c, l in (('A', 'C0', 'H_A: rad/s'), ('B', 'C3', 'H_B: deg/s')):
    ax[0].scatter(d.q_angle_rad, d[f'gyro_angle_{h}'], s=12, c=c, label=l)
mx = d.q_angle_rad.max(); ax[0].plot([0, mx], [0, mx], 'k--', lw=.8, label='y = x (agreement)'); ax[0].set_xscale('log'); ax[0].set_yscale('log')
ax[0].set_xlabel('rotation angle from orientation quaternion [rad] (3 s windows)'); ax[0].set_ylabel('rotation angle from integrated gyro [rad]'); ax[0].legend(); ax[0].set_title('gyro unit hypotheses vs quaternion rotation')
tt = t - t[0]; ax[1].plot(tt, wn, lw=.4, label='|w| raw'); [ax[1].axvspan(s['start_s'], s['end_s'], color='C1', alpha=.25) for s in turns]
ax[1].axvspan(t[sm_][0] - t[0], t[sm_][-1] - t[0], color='0.8'); ax[1].set_xlabel('time [s]'); ax[1].set_ylabel('|w| [raw units]'); ax[1].set_title('turning segments (orange) and static window (grey)')
fig.tight_layout(); fig.savefig(f'{O}/gyro_unit_hypotheses.png', dpi=110)
print(json.dumps(out, indent=1))
