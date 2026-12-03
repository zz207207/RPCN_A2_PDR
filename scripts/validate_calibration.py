#!/usr/bin/env python
"""Validate imu_calibrated.csv against the raw CSV; writes results/calibration/{validation.json,calibration_compare.png}.
Usage (project root): python scripts/validate_calibration.py"""
import csv, json, numpy as np
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
cfg = json.load(open('config/calibration.json', encoding='utf-8')); p = cfg['si_parameters']
bias = np.array(p['acc_bias_m_s2'] + p['gyro_bias_rad_s']); scale = np.array(p['acc_scale'] + p['gyro_scale'])
def load(path):
    with open(path, newline='', encoding='utf-8') as f:
        rd = csv.reader(f); h = next(rd); rows = list(rd)
    return h, rows
h0, r0 = load('data/processed/imu_raw.csv'); h1, r1 = load(cfg['input_csv']); h2, r2 = load(cfg['output_csv'])
V = ['ax', 'ay', 'az', 'gx', 'gy', 'gz']; iv = [h0.index(c) for c in V]; other = [i for i in range(len(h0)) if i not in iv]
num = lambda r: np.array([[float(x[i]) for i in iv] for x in r])
raw, cal = num(r1), num(r2)
out = {'rows': {'imu_raw.csv': len(r0), 'imu_raw_docker.csv': len(r1), 'imu_calibrated.csv': len(r2)},
       'raw_csv_equals_docker_csv_text': r0 == r1, 'header_identical': h0 == h1 == h2,
       'non_measurement_columns_identical_text(timestamps,seq,frame_id,rel_time)': all([x[i] for i in other] == [y[i] for i in other] for x, y in zip(r1, r2)) and len(r1) == len(r2),
       'timestamps_identical': [x[1] for x in r1] == [x[1] for x in r2] and [x[0] for x in r1] == [x[0] for x in r2],
       'nan_or_inf_in_calibrated': int((~np.isfinite(cal)).sum())}
st = lambda a: {'mean': a.mean(0).tolist(), 'std': a.std(0, ddof=1).tolist(), 'min': a.min(0).tolist(), 'max': a.max(0).tolist()}
out['axes'] = V; out['raw'] = st(raw); out['calibrated'] = st(cal); corr = cal - raw
out['correction_cal_minus_raw'] = {'mean': corr.mean(0).tolist(), 'min': corr.min(0).tolist(), 'max': corr.max(0).tolist()}
back = cal * (1 + scale) + bias
out['inverse_check'] = {'max_abs_error_raw_vs_cal*(1+s)+b': back.__sub__(raw).__abs__().max(0).tolist(),
                        'max_abs_error_overall': float(np.abs(back - raw).max()),
                        'note': 'float64 round-off only expected (~1e-15)'}
# independent re-derivation of the expected output with exact fractions-free float formulas, element-wise loop for 5 random rows
rng = np.random.default_rng(0); sel = rng.choice(len(raw), 5, replace=False)
out['spot_check_elementwise'] = [bool(all(abs(cal[k, j] - (raw[k, j] - bias[j]) / (1 + scale[j])) == 0 for j in range(6))) for k in sel]
# static-phase check (end of recording); recomputed with the same heuristic as qc_imu.py (1 s windows)
t = (np.array([int(x[1]) for x in r1]) - int(r1[0][1])) * 1e-9; win = np.floor(t).astype(int)
def static_mask(a, g):
    an, gn = np.linalg.norm(a, axis=1), np.linalg.norm(g, axis=1); s = np.zeros(len(a), bool)
    for w in range(win.max() + 1):
        m = win == w
        if m.sum() > 10 and gn[m].mean() < 0.05 and an[m].std() < 0.1: s |= m
    return s
sm = static_mask(raw[:, :3], raw[:, 3:])
g0 = 9.81255
if sm.sum() > 200:
    an_r, an_c = np.linalg.norm(raw[sm, :3], axis=1), np.linalg.norm(cal[sm, :3], axis=1)
    out['static_window_check'] = {'n_samples': int(sm.sum()), 'seconds': float(sm.sum() / 100),
        'accel_norm_mean_raw': float(an_r.mean()), 'accel_norm_mean_cal': float(an_c.mean()), 'A1_local_gravity': g0,
        'accel_norm_minus_g_raw': float(an_r.mean() - g0), 'accel_norm_minus_g_cal': float(an_c.mean() - g0),
        'gyro_mean_raw_rad_s': raw[sm, 3:].mean(0).tolist(), 'gyro_mean_cal_rad_s': cal[sm, 3:].mean(0).tolist(),
        'caveat': 'one short static segment at the end of one dynamic recording, unknown orientation and thermal state; informational only, NOT proof that the calibration is valid, and no values were altered to match g or zero.'}
json.dump(out, open('results/calibration/validation.json', 'w'), indent=1)
tt = t; fig, ax = plt.subplots(6, 1, figsize=(12, 13), sharex=True)
lab = ['ax [m/s²]', 'ay [m/s²]', 'az [m/s²]', 'gx [rad/s]', 'gy [rad/s]', 'gz [rad/s]']
for j in range(6):
    ax[j].plot(tt, raw[:, j], lw=.5, label='raw'); ax[j].plot(tt, cal[:, j], lw=.5, label='calibrated'); ax[j].set_ylabel(lab[j])
    if sm.any(): ax[j].axvspan(tt[sm][0], tt[sm][-1], color='0.88', zorder=0)
ax[0].legend(loc='upper right', ncol=2); ax[-1].set_xlabel('time since first sample [s] (header stamp); grey = static window')
fig.suptitle('Raw vs A1-calibrated IMU (differences are tiny relative to motion; see correction stats)'); fig.tight_layout(); fig.savefig('results/calibration/calibration_compare.png', dpi=100)
fig, ax = plt.subplots(2, 1, figsize=(12, 6), sharex=True)
for j in range(3): ax[0].plot(tt, corr[:, j], label=V[j])
for j in range(3, 6): ax[1].plot(tt, corr[:, j], label=V[j])
ax[0].set_ylabel('cal − raw [m/s²]'); ax[1].set_ylabel('cal − raw [rad/s]'); ax[0].legend(ncol=3); ax[1].legend(ncol=3); ax[1].set_xlabel('time [s]')
fig.tight_layout(); fig.savefig('results/calibration/correction_applied.png', dpi=100)
print(json.dumps({k: v for k, v in out.items() if k not in ('raw', 'calibrated')}, indent=1))
