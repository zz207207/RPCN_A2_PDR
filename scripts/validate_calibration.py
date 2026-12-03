#!/usr/bin/env python
"""Independent, full row-by-row validation of data/processed/imu_calibrated.csv.
Deliberately does NOT import or call scripts/calibrate_imu.py and does not use numpy for the calibration arithmetic:
expected values are recomputed in plain Python float64 per row and per axis from the A1 parameters typed in below
(taken from the task statement; they are also checked against config/calibration.json).
Writes results/calibration_validation/{validation.json,validation_report.md,calibration_compare.png,correction_applied.png}.
Usage (project root): python scripts/validate_calibration.py        Exit code 1 if any check FAILs."""
import csv, json, math, re, sys
OUT = 'results/calibration_validation'
ACC_BIAS = [-0.0253, 0.0546, 0.0125]; ACC_SCALE = [0.000156, -0.000582, 0.000058]       # m/s^2, dimensionless
GYR_BIAS = [-0.00503, -0.00037, -0.00287]; GYR_SCALE = [0.0, 0.0, 0.0]                  # rad/s, dimensionless
ATOL, RTOL = 1e-10, 1e-12
AX = ['ax', 'ay', 'az', 'gx', 'gy', 'gz']
def load(p):
    with open(p, newline='', encoding='utf-8') as f:
        r = csv.reader(f); h = next(r); return h, list(r)
h_raw, raw = load('data/processed/imu_raw.csv'); h_dk, dk = load('data/processed/imu_raw_docker.csv'); h_cal, cal = load('data/processed/imu_calibrated.csv')
cfg = json.load(open('config/calibration.json', encoding='utf-8'))['si_parameters']
res = {}; checks = []
def chk(name, ok, detail=''): checks.append({'check': name, 'result': 'PASS' if ok else 'FAIL', 'detail': detail})
# ---- 1.1 structure
chk('row counts equal (raw, docker, calibrated)', len(raw) == len(dk) == len(cal), f'{len(raw)}, {len(dk)}, {len(cal)}')
chk('column names identical in the three CSVs', h_raw == h_dk == h_cal, ','.join(h_cal))
chk('imu_raw.csv and imu_raw_docker.csv identical (text, every cell)', raw == dk and h_raw == h_dk)
ib, ih, ir, isq, ifr = (h_cal.index(c) for c in ('bag_time_ns', 'header_stamp_ns', 'rel_time_s', 'seq', 'frame_id')); iv = [h_cal.index(c) for c in AX]
other = [i for i in range(len(h_cal)) if i not in iv]
bad = [k for k in range(len(raw)) if [raw[k][i] for i in other] != [cal[k][i] for i in other]]
chk('non-measurement columns (bag_time_ns, header_stamp_ns, rel_time_s, seq, frame_id) identical row by row, same order', not bad, f'differing rows: {len(bad)}')
isint = lambda s: re.fullmatch(r'\d+', s) is not None
chk('timestamps are plain integer nanosecond strings', all(isint(r[ib]) and isint(r[ih]) for r in cal))
hs = [int(r[ih]) for r in cal]; bt = [int(r[ib]) for r in cal]
chk('header_stamp_ns strictly increasing (no duplicates, monotonic)', all(b > a for a, b in zip(hs, hs[1:])), f'duplicates={len(hs) - len(set(hs))}')
chk('bag_time_ns strictly increasing', all(b > a for a, b in zip(bt, bt[1:])), f'duplicates={len(bt) - len(set(bt))}')
chk('seq contiguous', all(int(b[isq]) - int(a[isq]) == 1 for a, b in zip(cal, cal[1:])))
chk('rel_time_s == (header_stamp_ns - first)*1e-9 within 1e-9 s', all(abs(float(r[ir]) - (int(r[ih]) - hs[0]) * 1e-9) <= 1e-9 for r in cal))
chk('frame_id constant', len({r[ifr] for r in cal}) == 1, cal[0][ifr])
vals_raw = [[float(r[i]) for i in iv] for r in raw]; vals_cal = [[float(r[i]) for i in iv] for r in cal]
chk('no NaN/Inf/empty in raw or calibrated measurements', all(math.isfinite(v) for row in vals_raw + vals_cal for v in row))
chk('parameters typed here equal config/calibration.json', cfg['acc_bias_m_s2'] == ACC_BIAS and cfg['acc_scale'] == ACC_SCALE and cfg['gyro_bias_rad_s'] == GYR_BIAS and cfg['gyro_scale'] == GYR_SCALE)
# ---- 1.2 forward check
BIAS, SCALE = ACC_BIAS + GYR_BIAS, ACC_SCALE + GYR_SCALE
def stats(pairs, times, label):
    out = {}
    for j, a in enumerate(AX):
        errs = [abs(p[j] - e[j]) for p, e in pairs]; n = len(errs); k = max(range(n), key=errs.__getitem__)
        over = sum(1 for (p, e), er in zip(pairs, errs) if er > ATOL + RTOL * abs(e[j]))
        out[a] = {'max_abs_error': errs[k], 'mean_abs_error': sum(errs) / n, 'rmse': math.sqrt(sum(x * x for x in errs) / n),
                  'n_over_tolerance': over, 'worst_row_index_0based': k, 'worst_csv_line': k + 2, 'worst_header_stamp_ns': times[k], 'worst_seq': int(cal[k][isq])}
    return out
exp = [[(r[j] - BIAS[j]) / (1.0 + SCALE[j]) for j in range(6)] for r in vals_raw]          # acc: (raw-b)/(1+s); gyro: (raw-b)/(1+0) == raw-b
gyro_exact = all((vals_raw[k][j] - BIAS[j]) / 1.0 == vals_raw[k][j] - BIAS[j] for k in range(0, len(raw), 1) for j in (3, 4, 5))
fw = stats(list(zip(vals_cal, exp)), hs, 'forward'); res['forward_calibration_error'] = fw
chk('forward: all 6 axes, all rows within atol 1e-10 + rtol 1e-12*|expected|', all(v['n_over_tolerance'] == 0 for v in fw.values()), f"max abs error over all axes = {max(v['max_abs_error'] for v in fw.values()):.3e}")
chk('gyro: (raw-b)/1.0 identical to raw-b for every row', gyro_exact)
# ---- 1.3 inverse check
rec = [[vals_cal[k][j] * (1.0 + SCALE[j]) + BIAS[j] for j in range(6)] for k in range(len(raw))]
inv = stats(list(zip(rec, vals_raw)), hs, 'inverse'); res['inverse_reconstruction_error'] = inv
chk('inverse: cal*(1+s)+b reproduces raw within tolerance (all rows, all axes)', all(v['n_over_tolerance'] == 0 for v in inv.values()), f"max abs error = {max(v['max_abs_error'] for v in inv.values()):.3e}")
# ---- calibrated CSV precision: do the written strings round-trip exactly?
chk('calibrated CSV text round-trips float64 exactly (repr precision)', all(repr(float(r[i])) == r[i] for r in cal for i in iv))
# ---- self-test: the checker must FAIL on deliberately wrong calibrations (proves the tolerance has power)
def n_over(bias, scale):
    e = [[(r[j] - bias[j]) / (1.0 + scale[j]) for j in range(6)] for r in vals_raw]
    return sum(1 for k in range(len(e)) for j in range(6) if abs(vals_cal[k][j] - e[k][j]) > ATOL + RTOL * abs(e[k][j]))
neg = {'wrong sign of ax bias': n_over([-BIAS[0]] + BIAS[1:], SCALE), 'ay scale off by 1 ppm': n_over(BIAS, [SCALE[0], SCALE[1] + 1e-6] + SCALE[2:]),
       'gz bias off by 1e-6 rad/s': n_over(BIAS[:5] + [BIAS[5] + 1e-6], SCALE), 'uncalibrated (raw) data': n_over([0] * 6, [0] * 6)}
res['negative_control_rows*axes_over_tolerance'] = neg
chk('self-test: validator flags every deliberately wrong calibration (count > 0)', all(v > 0 for v in neg.values()), str(neg))
# ---- summary statistics raw vs calibrated and correction
def col(m, j): return [row[j] for row in m]
def desc(x):
    n = len(x); mu = sum(x) / n; sd = math.sqrt(sum((v - mu) ** 2 for v in x) / (n - 1)); return {'mean': mu, 'std': sd, 'min': min(x), 'max': max(x)}
res['summary'] = {a: {'raw': desc(col(vals_raw, j)), 'calibrated': desc(col(vals_cal, j)), 'correction_cal_minus_raw': desc([c - r for c, r in zip(col(vals_cal, j), col(vals_raw, j))])} for j, a in enumerate(AX)}
res['n_rows'] = len(raw); res['tolerance'] = {'atol': ATOL, 'rtol': RTOL}; res['checks'] = checks
res['overall'] = 'PASS' if all(c['result'] == 'PASS' for c in checks) else 'FAIL'
json.dump(res, open(f'{OUT}/validation.json', 'w'), indent=1)
# ---- report
L = ['# Calibration validation report', '', f"Overall: **{res['overall']}**  (rows: {len(raw)}, every row and every axis checked; tolerance |diff| <= {ATOL:g} + {RTOL:g}*|expected|)", '',
     'Independent implementation: plain-Python float64 per element; does not import `calibrate_imu.py`.', '', '| # | Check | Result | Detail |', '|---|---|---|---|']
L += [f"| {i + 1} | {c['check']} | **{c['result']}** | {c['detail']} |" for i, c in enumerate(checks)]
for title, key in (('Forward check: calibrated CSV vs independently computed expected', 'forward_calibration_error'), ('Inverse check: reconstructed raw vs raw CSV', 'inverse_reconstruction_error')):
    L += ['', f'## {title}', '', '| axis | max abs error | mean abs error | RMSE | samples over tolerance | worst row (CSV line / seq / header_stamp_ns) |', '|---|---|---|---|---|---|']
    L += [f"| {a} | {v['max_abs_error']:.3e} | {v['mean_abs_error']:.3e} | {v['rmse']:.3e} | {v['n_over_tolerance']} | {v['worst_csv_line']} / {v['worst_seq']} / {v['worst_header_stamp_ns']} |" for a, v in res[key].items()]
L += ['', '## Raw vs calibrated (all rows)', '', '| axis | raw mean | cal mean | raw std | cal std | raw min / max | cal min / max | correction mean | correction min / max |', '|---|---|---|---|---|---|---|---|---|']
for a, v in res['summary'].items():
    r, c, d = v['raw'], v['calibrated'], v['correction_cal_minus_raw']
    L.append(f"| {a} | {r['mean']:.5f} | {c['mean']:.5f} | {r['std']:.5f} | {c['std']:.5f} | {r['min']:.5f} / {r['max']:.5f} | {c['min']:.5f} / {c['max']:.5f} | {d['mean']:.6f} | {d['min']:.6f} / {d['max']:.6f} |")
L += ['', '## Negative controls (self-test)', '', 'Number of (row, axis) values flagged when the checker is given a wrong calibration (must be > 0):', '']
L += [f'- {k}: {v}' for k, v in neg.items()]
L += ['', 'Notes: the errors above are float64 round-off scale because the CSV stores `repr()` of float64 values (exact round trip); no tolerance had to be relaxed. '
      'This validates the arithmetic of the file against the stated A1 parameters, not the physical correctness of the A1 parameters.']
open(f'{OUT}/validation_report.md', 'w', encoding='utf-8').write('\n'.join(L) + '\n')
# ---- figures
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
t = [(h - hs[0]) * 1e-9 for h in hs]; lab = ['ax [m/s²]', 'ay [m/s²]', 'az [m/s²]', 'gx [rad/s]', 'gy [rad/s]', 'gz [rad/s]']
fig, ax = plt.subplots(6, 1, figsize=(12, 13), sharex=True)
for j in range(6):
    ax[j].plot(t, col(vals_raw, j), lw=.5, label='raw'); ax[j].plot(t, col(vals_cal, j), lw=.5, label='calibrated'); ax[j].set_ylabel(lab[j])
ax[0].legend(loc='upper right', ncol=2); ax[-1].set_xlabel('time since first sample [s] (header stamp)'); fig.suptitle('Raw vs A1-calibrated IMU'); fig.tight_layout(); fig.savefig(f'{OUT}/calibration_compare.png', dpi=100)
fig, ax = plt.subplots(2, 1, figsize=(12, 6), sharex=True)
for j in range(6): ax[j // 3].plot(t, [c[j] - r[j] for c, r in zip(vals_cal, vals_raw)], label=AX[j])
ax[0].set_ylabel('cal − raw [m/s²]'); ax[1].set_ylabel('cal − raw [rad/s]'); ax[0].legend(ncol=3); ax[1].legend(ncol=3); ax[1].set_xlabel('time [s]'); fig.tight_layout(); fig.savefig(f'{OUT}/correction_applied.png', dpi=100)
print(f"overall={res['overall']}"); [print(c['result'], '-', c['check']) for c in checks]
for k in ('forward_calibration_error', 'inverse_reconstruction_error'): print(k, {a: (f"{v['max_abs_error']:.2e}", f"{v['rmse']:.2e}", v['n_over_tolerance']) for a, v in res[k].items()})
print('negative controls', neg)
sys.exit(0 if res['overall'] == 'PASS' else 1)
