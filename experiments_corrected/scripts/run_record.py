# Run every model version on one record.  Usage: python scripts/run_record.py D2|G4_1613|G4_1616|G4_1620
# Versions (L = label used in tables/figures):
#   2D-CV : CV0 original | CV1 tilt-aware heading (gyro-only attitude) | CVd heading = device quaternion yaw | CV2 = CV1 + stop at rest windows
#   2D-ACC: ACC0 original | ACC1 tilt-compensated (device attitude; X/Y of the SAME computation as INS_A) | ACCg same with gyro-only attitude
#   3D-INS: INS0 original (gyro-only, first-quaternion tilt) | INS1 gyro-only, tilt from start rest window | INS1g = INS1 + static-window gyro bias
#           (extra calibration, separate label) | INS_A device attitude | INS_Z = INS_A + ZUPT | INS_R = INS_A + retrospective
#           constant world residual from end-window velocity | INS0_T, INS_A_T = same with device-time dt
# Calibration sets: raw; A1 only for the Group14 device (D2). The A1 parameters are NOT applied to other devices.
import os, sys
import numpy as np
import pandas as pd
sys.path.insert(0, os.path.dirname(__file__))
import imucore as ic

rec = sys.argv[1]
out = f"results/{rec}"
os.makedirs(out + "/traj", exist_ok=True)
imu = pd.read_csv(f"data/{rec}/imu.csv")
tref = pd.read_csv(f"data/{rec}/tref.csv")
stamp = imu["stamp_ns"].to_numpy(dtype=np.int64)
t = (stamp - stamp[0]) / 1e9
T_end = t[-1]
n = len(t)
dt_host = ic.host_dt(stamp)
try:
    dt_dev, n_fallback = ic.device_dt(stamp, tref)
except ValueError as e:
    dt_dev, n_fallback = None, -1
    print("device time unusable:", e)
acc_raw, gyr_raw = imu[["ax", "ay", "az"]].to_numpy(), imu[["gx", "gy", "gz"]].to_numpy()
q = imu[["qx", "qy", "qz", "qw"]].to_numpy()
calibs = {"raw": (acc_raw, gyr_raw)}
if rec == "D2":                                    # same device as the A1 estimate (Group14); other devices: not assumed
    calibs["A1"] = ic.calibrate(acc_raw, gyr_raw, ic.A1)
R_dev = ic.device_attitude(q)
R0_quat = ic.initial_attitude_from_quaternion(q[0])

# ---------------- rest CANDIDATES (IMU only, computed from RAW signals, shared by every calibration; not confirmed facts) ----------------
an, wn = np.linalg.norm(acc_raw, axis=1), np.linalg.norm(gyr_raw, axis=1)
strict_sup = ic.find_windows(t, an, wn, ic.RULE_STRICT)
loose_sup = ic.find_windows(t, an, wn, ic.RULE_LOOSE)
# initial-tilt window hierarchy (fixed for every record): strict start candidate, else loose start candidate, else first quaternion
start_strict = next(((s, e) for s, e in strict_sup if s < 15.0), None)
start_loose = next(((s, e) for s, e in loose_sup if s < 15.0), None)
start_win = start_strict if start_strict is not None else start_loose
start_kind = "strict" if start_strict is not None else ("loose" if start_loose is not None else "none")
end_win = next(((s, e) for s, e in strict_sup if e > T_end - 1.0), None)
rest_mask = ic.mask_of(t, strict_sup)
wrows = []
for kind, lst in [("strict rule: rest candidates (ZUPT / end constraint / residual checks)", strict_sup), ("loose rule: start-of-record candidate (initial tilt)", loose_sup)]:
    for s, e in lst:
        wrows.append([rec, kind, round(s, 2), round(e, 2), round(e - s, 2), "start" if s < 15 else ("end" if e > T_end - 1 else "middle")])
pd.DataFrame(wrows, columns=["record", "rule", "start_s", "end_s", "duration_s", "position"]).to_csv(f"{out}/windows.csv", index=False)
print(rec, "samples", n, "duration %.1f s" % T_end, "| start window:", start_win, "| end window:", end_win, "| rest windows:", [(round(a, 1), round(b, 1)) for a, b in strict_sup])

# ---------------- initial tilt, static gyro bias, residual checks per calibration ----------------
init_rows, gb_rows, res_rows = [], [], []
init_R0, sgb = {}, {}
sw_mask = ic.mask_of(t, [start_win]) if start_win else np.zeros(n, dtype=bool)
for cname, (acc, gyr) in calibs.items():
    if start_win is not None:
        init_R0[cname] = ic.tilt_from_specific_force(acc[sw_mask].mean(axis=0))
        src = "%s start candidate mean specific force (%.1f-%.1f s, %d samples)" % (start_kind, start_win[0], start_win[1], sw_mask.sum())
    else:
        init_R0[cname] = R0_quat
        src = "FALLBACK: first device quaternion (no start candidate)"
    r_q = np.degrees(ic.Rotation.from_matrix(R0_quat).as_euler("ZYX")[[2, 1]])
    r_w = np.degrees(ic.Rotation.from_matrix(init_R0[cname]).as_euler("ZYX")[[2, 1]])
    init_rows.append([rec, cname, src, *np.round(r_q, 3), *np.round(r_w, 3), round(float(np.degrees(np.arccos(np.clip((R0_quat.T[2] @ init_R0[cname].T[2]), -1, 1)))), 3)])
    # static-window gyro bias (extra calibration): mean angular velocity over supported rest windows of this data version
    gmask = rest_mask                      # only the strict rest candidates; the loose start candidate is not used for gyro bias
    if gmask.sum() >= 100:
        sgb[cname] = gyr[gmask].mean(axis=0)
    for wname, win in [("start", start_win), ("end", end_win)]:
        if win is None:
            continue
        m = ic.mask_of(t, [win])
        g_mean = gyr[m].mean(axis=0)
        f_res = np.einsum("nij,nj->ni", R_dev[m], acc[m]).mean(axis=0) + ic.G_VEC
        up = np.einsum("nji,j->ni", R_dev[m], [0, 0, 1]); fn = acc[m] / np.linalg.norm(acc[m], axis=1)[:, None]
        res_rows.append([rec, cname, wname, round(win[0], 2), round(win[1], 2), *np.round(g_mean, 5), round(float(np.linalg.norm(g_mean)), 5),
                         *np.round(f_res, 4), round(float(np.hypot(f_res[0], f_res[1])), 4),
                         round(float(np.degrees(np.arccos(np.clip((up * fn).sum(1), -1, 1))).mean()), 3)])
pd.DataFrame(init_rows, columns=["record", "calibration", "initial tilt source", "roll_quat_deg", "pitch_quat_deg", "roll_used_deg", "pitch_used_deg", "tilt_difference_deg"]).to_csv(f"{out}/init_tilt.csv", index=False)
pd.DataFrame(res_rows, columns=["record", "calibration", "window", "start_s", "end_s", "gyro_mean_x", "gyro_mean_y", "gyro_mean_z", "gyro_mean_norm_rads",
                                "accel_residual_x", "accel_residual_y", "accel_residual_z", "accel_residual_horizontal", "quat_vs_accel_tilt_deg"]
             ).to_csv(f"{out}/rest_window_residuals.csv", index=False)

# ---------------- versions ----------------
versions = {}      # key -> dict(family, label, calib, xyz arrays...)


def put(key, family, label, calib, p, v, heading, note="", constrained=False):
    versions[(key, calib)] = dict(key=key, family=family, label=label, calib=calib, p=p, v=v, heading=heading, note=note, constrained=constrained)


def two_d(p2, v2):
    p = np.full((len(p2), 3), np.nan); p[:, :2] = p2
    v = np.full((len(v2), 3), np.nan); v[:, :2] = v2
    return p, v


R_gyro = {}
for cname, (acc, gyr) in calibs.items():
    # ---- 2D-CV ----
    psi0 = ic.heading_body_gz(dt_host, gyr[:, 2])
    p, v = ic.cv_positions(dt_host, psi0); put("CV0", "2D-CV", "original (body gz)", cname, *two_d(p, v), psi0)
    psi1, Rg = ic.heading_tilt_aware(dt_host, gyr, init_R0[cname])
    p, v = ic.cv_positions(dt_host, psi1); put("CV1", "2D-CV", "tilt-aware heading", cname, *two_d(p, v), psi1)
    psid = ic.heading_of(R_dev)
    p, v = ic.cv_positions(dt_host, psid); put("CVd", "2D-CV", "device quaternion yaw (attitude-aided)", cname, *two_d(p, v), psid)
    if rest_mask.any():
        p, v = ic.cv_positions(dt_host, psi1, rest_mask=rest_mask); put("CV2", "2D-CV", "tilt-aware + stop at rest windows", cname, *two_d(p, v), psi1, constrained=True)
    # ---- 2D-ACC ----
    psia, p, v = ic.integrate_2d_acc_original(dt_host, gyr[:, 2], acc[:, 0], acc[:, 1]); put("ACC0", "2D-ACC", "original (body ax, ay)", cname, *two_d(p, v), psia)
    pa, va = ic.integrate_world(dt_host, acc, R_dev)
    put("ACC1", "2D-ACC", "tilt-compensated (device attitude, X/Y)", cname, pa[:, [0, 1, 2]] * np.array([1, 1, np.nan]), va * np.array([1, 1, np.nan]), ic.heading_of(R_dev))
    Rgo = ic.gyro_attitude(dt_host, gyr, init_R0[cname])
    pg, vg = ic.integrate_world(dt_host, acc, Rgo)
    put("ACCg", "2D-ACC", "tilt-compensated (gyro-only attitude, X/Y)", cname, pg * np.array([1, 1, np.nan]), vg * np.array([1, 1, np.nan]), ic.heading_of(Rgo))
    # ---- 3D-INS ----
    R_gyro[(cname, "INS0")] = ic.gyro_attitude(dt_host, gyr, R0_quat)
    p, v = ic.integrate_world(dt_host, acc, R_gyro[(cname, "INS0")]); put("INS0", "3D-INS", "original (gyro-only, first-quaternion tilt)", cname, p, v, ic.heading_of(R_gyro[(cname, "INS0")]))
    R_gyro[(cname, "INS1")] = Rgo
    p, v = ic.integrate_world(dt_host, acc, Rgo); put("INS1", "3D-INS", "gyro-only, tilt from start rest candidate" if start_win else "gyro-only, quaternion tilt (no start window)", cname, p, v, ic.heading_of(Rgo))
    if cname in sgb:
        Rb = ic.gyro_attitude(dt_host, gyr - sgb[cname], init_R0[cname])
        R_gyro[(cname, "INS1g")] = Rb
        p, v = ic.integrate_world(dt_host, acc, Rb); put("INS1g", "3D-INS", "INS1 + static-window gyro bias (extra calibration)", cname, p, v, ic.heading_of(Rb))
    p_a, v_a = ic.integrate_world(dt_host, acc, R_dev); put("INS_A", "3D-INS", "device attitude (aided)", cname, p_a, v_a, ic.heading_of(R_dev))
    if rest_mask.any():
        p, v = ic.integrate_world(dt_host, acc, R_dev, rest_mask=rest_mask); put("INS_Z", "3D-INS", "device attitude + ZUPT", cname, p, v, ic.heading_of(R_dev), constrained=True)
    if end_win is not None:
        b = ic.estimate_bias_world(t, v_a, ic.mask_of(t, [end_win]))
        p, v = ic.integrate_world(dt_host, acc, R_dev, bias_world=b); put("INS_R", "3D-INS", "device attitude + retrospective constant residual", cname, p, v, ic.heading_of(R_dev), note="b=%s" % np.round(b, 5), constrained=True)
    if dt_dev is not None:
        p, v = ic.integrate_world(dt_dev, acc, R_gyro[(cname, "INS0")]); put("INS0_T", "3D-INS", "INS0 with device-time dt", cname, p, v, ic.heading_of(R_gyro[(cname, "INS0")]))
        p, v = ic.integrate_world(dt_dev, acc, R_dev); put("INS_A_T", "3D-INS", "INS_A with device-time dt", cname, p, v, ic.heading_of(R_dev))

# ---------------- metrics (estimated displacements and consistency diagnostics, no ground truth) ----------------
walk = (t > 10) & (t < T_end - 10)
heading_dev = ic.heading_of(R_dev)
rows = []
for (key, cname), d in versions.items():
    p, v, h = d["p"], d["v"], d["heading"]
    sp = np.sqrt(np.nansum(v ** 2, axis=1))
    sp_h = np.hypot(v[:, 0], v[:, 1])
    r = dict(record=rec, key=key, family=d["family"], label=d["label"], calibration=cname, constrained=d["constrained"], note=d["note"],
             horizontal_end_m=float(np.hypot(p[-1, 0] - p[0, 0], p[-1, 1] - p[0, 1])),
             vertical_end_m=float(abs(p[-1, 2] - p[0, 2])) if np.isfinite(p[-1, 2]) else np.nan,
             total_heading_change_deg=float(np.degrees(h[-1] - h[0])),
             max_speed_mps=float(sp.max()), median_walking_speed_mps=float(np.median(sp[walk])),
             heading_minus_device_yaw_end_deg=float(np.degrees((h[-1] - h[0]) - (heading_dev[-1] - heading_dev[0]))),
             speed_in_end_window_mean_mps=float(sp[ic.mask_of(t, [end_win])].mean()) if end_win else np.nan,
             tilt_diff_vs_device_end_deg=np.nan, tilt_diff_vs_device_mean_deg=np.nan)
    if (cname, key) in R_gyro:
        td = ic.tilt_difference_deg(R_gyro[(cname, key)], R_dev)
        r["tilt_diff_vs_device_end_deg"], r["tilt_diff_vs_device_mean_deg"] = float(td[-1]), float(td.mean())
    rows.append(r)
    sel = np.r_[0:n:10, n - 1]                                     # 10 Hz storage
    pd.DataFrame({"time_s": t[sel], "x": p[sel, 0], "y": p[sel, 1], "z": p[sel, 2], "vx": v[sel, 0], "vy": v[sel, 1], "vz": v[sel, 2],
                  "heading_rad": h[sel]}).to_csv(f"{out}/traj/{key}_{cname}.csv", index=False, float_format="%.6g")
pd.DataFrame(rows).to_csv(f"{out}/metrics.csv", index=False)

# attitude-difference time series (gyro-only versions vs device attitude), 1 Hz
td_cols = {"time_s": t}
for (cname, key), R in R_gyro.items():
    td_cols[f"tilt_diff_{key}_{cname}_deg"] = ic.tilt_difference_deg(R, R_dev)
pd.DataFrame(td_cols).iloc[::100].to_csv(f"{out}/tilt_difference_timeseries.csv", index=False, float_format="%.5g")

# ---------------- gyro bias table ----------------
for cname in calibs:
    for wname, win in [("start", start_win), ("end", end_win)]:
        if win is not None:
            m = ic.mask_of(t, [win])
            gb_rows.append([rec, cname, wname, round(win[0], 2), round(win[1], 2), *np.round(calibs[cname][1][m].mean(axis=0), 5)])
    if cname in sgb:
        gb_rows.append([rec, cname, "used for INS1g (all strict rest windows)", np.nan, np.nan, *np.round(sgb[cname], 5)])
pd.DataFrame(gb_rows, columns=["record", "calibration", "window", "start_s", "end_s", "gyro_mean_x", "gyro_mean_y", "gyro_mean_z"]).to_csv(f"{out}/gyro_residual_bias.csv", index=False)

# ---------------- sensitivity ----------------
sens = []
for cname, (acc, gyr) in calibs.items():
    for init_name, R0 in [("first quaternion", R0_quat), ("start-window accel", init_R0[cname])]:
        for bias_name, bvec in [("none", np.zeros(3))] + ([("static-window gyro bias", sgb[cname])] if cname in sgb else []):
            for dt_name, dtv in [("host dt", dt_host)] + ([("device dt", dt_dev)] if dt_dev is not None else []):
                R = ic.gyro_attitude(dtv, gyr - bvec, R0)
                p, v = ic.integrate_world(dtv, acc, R)
                sens.append([rec, cname, "3D gyro-only", init_name, bias_name, dt_name, float(np.hypot(p[-1, 0], p[-1, 1])), float(abs(p[-1, 2])),
                             float(ic.tilt_difference_deg(R, R_dev)[-1]), float(np.degrees(ic.heading_of(R)[-1] - heading_dev[-1] + heading_dev[0]))])
    for dv in [-0.1, 0.0, 0.1]:
        for ax_i, ax_n in [(0, "x"), (1, "y")]:
            v0 = np.zeros(3); v0[ax_i] = dv
            p, v = ic.integrate_world(dt_host, acc, R_dev, v0=v0)
            sens.append([rec, cname, "device attitude", "-", "-", "v0_%s = %+.1f m/s" % (ax_n, dv), float(np.hypot(p[-1, 0], p[-1, 1])), float(abs(p[-1, 2])), np.nan, np.nan])
pd.DataFrame(sens, columns=["record", "calibration", "family", "initial tilt", "gyro bias", "variant", "horizontal_end_m", "vertical_end_m", "tilt_diff_vs_device_end_deg", "heading_diff_vs_device_end_deg"]).to_csv(f"{out}/sensitivity.csv", index=False)
# rest-window threshold sensitivity
rs = []
for a_s, w_m in [(0.15, 0.06), (0.20, 0.08), (0.30, 0.12)]:
    sup = ic.find_windows(t, an, wn, dict(a_std=a_s, w_mean=w_m, g_tol=0.30))
    rs.append([rec, a_s, w_m, len(sup), round(sum(e - s for s, e in sup), 2), "; ".join("%.1f-%.1f" % x for x in sup)])
pd.DataFrame(rs, columns=["record", "A_STD", "W_MEAN", "n_windows", "total_s", "windows"]).to_csv(f"{out}/rest_window_sensitivity.csv", index=False)

# time-base table
tb = [[rec, "host header", dt_host.mean() * 1e3, dt_host.std() * 1e3, dt_host.min() * 1e3, dt_host.max() * 1e3, dt_host.sum()]]
if dt_dev is not None:
    tb.append([rec, "device /imu/time_ref (%d fallback interval)" % n_fallback, dt_dev.mean() * 1e3, dt_dev.std() * 1e3, dt_dev.min() * 1e3, dt_dev.max() * 1e3, dt_dev.sum()])
pd.DataFrame(tb, columns=["record", "time base", "dt_mean_ms", "dt_std_ms", "dt_min_ms", "dt_max_ms", "total_s"]).to_csv(f"{out}/time_base.csv", index=False)
m = pd.DataFrame(rows)
pd.set_option("display.width", 250); pd.set_option("display.max_columns", 30)
print(m[["key", "calibration", "horizontal_end_m", "vertical_end_m", "total_heading_change_deg", "median_walking_speed_mps", "tilt_diff_vs_device_end_deg"]].round(2).to_string())
