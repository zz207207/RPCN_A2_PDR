#!/usr/bin/env python
"""Apply the A1 recommended calibration (config/calibration.json) to the raw IMU CSV.
calibrated = (raw - bias) / (1 + scale), per axis, float64. Only ax..gz change; all other columns are copied verbatim
(same rows, order, timestamps, column names). No filtering/interpolation/resampling/gravity removal/integration.
Usage (project root): python scripts/calibrate_imu.py"""
import csv, json
import numpy as np
cfg = json.load(open('config/calibration.json', encoding='utf-8'))
p = cfg['si_parameters']
bias = np.array(p['acc_bias_m_s2'] + p['gyro_bias_rad_s'], dtype=np.float64)
scale = np.array(p['acc_scale'] + p['gyro_scale'], dtype=np.float64)
with open(cfg['input_csv'], newline='', encoding='utf-8') as f:
    rd = csv.reader(f); head = next(rd); rows = list(rd)
idx = [head.index(c) for c in ['ax', 'ay', 'az', 'gx', 'gy', 'gz']]
raw = np.array([[float(r[i]) for i in idx] for r in rows], dtype=np.float64)
cal = (raw - bias) / (1.0 + scale)
with open(cfg['output_csv'], 'w', newline='', encoding='utf-8') as f:
    w = csv.writer(f); w.writerow(head)
    for r, c in zip(rows, cal):
        r = list(r)
        for i, v in zip(idx, c): r[i] = repr(float(v))
        w.writerow(r)
print('calibrated rows:', len(rows), '->', cfg['output_csv'])
