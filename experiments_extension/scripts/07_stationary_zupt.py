# Stage 2 (extension): conservative stationary candidates from RAW data, then zero-velocity updates (ZUPT).
#
# Detection rule (fixed, computed from RAW IMU only, so raw and calibrated runs share the same intervals):
#   a 1.0 s sliding window (100 samples) is "quiet" if
#       std(|a|)            < A_STD    (no step-induced acceleration swings),
#       mean(|omega|)       < W_MEAN   (no turning / swinging),
#       | mean(|a|) - g |   < G_TOL    (specific force is only gravity-sized),
#   a run of quiet windows must last >= MIN_DURATION; each run is then shortened by MARGIN on both sides.
# "IMU is quiet" is NOT proof that the velocity is zero (smooth constant-velocity motion would also look quiet),
# and "person stopped walking" is not proof of zero velocity of a hand-held / carried device. All intervals stay candidates.
#
# ZUPT used: hard reset. For every sample inside a candidate, v := 0 and the state is held (a := 0).
# Nothing uses start/end position, closure, or a route shape. Positions are not corrected, only integration is paused.
import os
import importlib
import numpy as np
import pandas as pd

A_STD, W_MEAN, G_TOL = 0.20, 0.08, 0.30      # m/s^2, rad/s, m/s^2   (set from the two clusters seen in Figure 8; see sensitivity table)
WINDOW = 100                                 # samples (~1.0 s at 100 Hz)
MIN_DURATION, MARGIN = 2.0, 0.5              # s
G = 9.81255


def find_candidates(t, acc_norm, gyr_norm, a_std, w_mean, g_tol):
    a_std_win = pd.Series(acc_norm).rolling(WINDOW, center=True, min_periods=WINDOW).std().to_numpy()
    a_mean_win = pd.Series(acc_norm).rolling(WINDOW, center=True, min_periods=WINDOW).mean().to_numpy()
    w_mean_win = pd.Series(gyr_norm).rolling(WINDOW, center=True, min_periods=WINDOW).mean().to_numpy()
    quiet = (a_std_win < a_std) & (w_mean_win < w_mean) & (np.abs(a_mean_win - G) < g_tol)   # NaN windows compare False
    runs, start = [], None
    for k in range(len(t)):
        if quiet[k] and start is None:
            start = k
        if (not quiet[k] or k == len(t) - 1) and start is not None:
            end = k if quiet[k] else k - 1
            runs.append((t[start], t[end]))
            start = None
    out = []
    for s, e in runs:
        if e - s >= MIN_DURATION:
            out.append((s + MARGIN, e - MARGIN)) if e - s > 2 * MARGIN else None
    return out, a_std_win, w_mean_win, quiet


if __name__ == "__main__":
    dataset = "D2"
    out_dir = f"results/{dataset}_attitude_aided"
    os.makedirs(out_dir, exist_ok=True)
    raw = pd.read_csv(f"data/{dataset}/imu_raw.csv")
    cal = pd.read_csv(f"data/{dataset}/imu_calibrated.csv")
    t = raw["time_s"].to_numpy()
    acc_norm = np.linalg.norm(raw[["ax", "ay", "az"]].to_numpy(), axis=1)
    gyr_norm = np.linalg.norm(raw[["gx", "gy", "gz"]].to_numpy(), axis=1)

    cands, a_std_win, w_mean_win, quiet = find_candidates(t, acc_norm, gyr_norm, A_STD, W_MEAN, G_TOL)
    walking = ~quiet & np.isfinite(a_std_win)
    rows = []
    for i, (s, e) in enumerate(cands):
        m = (t >= s) & (t <= e)
        rows.append({"candidate_id": "C%d" % (i + 1), "start_s": round(s, 3), "end_s": round(e, 3), "duration_s": round(e - s, 3),
                     "std_acc_norm_mps2": acc_norm[m].std(), "mean_gyro_norm_radps": gyr_norm[m].mean(),
                     "mean_acc_norm_mps2": acc_norm[m].mean(), "status": "candidate (unconfirmed)",
                     "note": "IMU quiet by fixed rule on raw data; zero velocity not verified"})
    cand_df = pd.DataFrame(rows)
    cand_df.to_csv(f"data/stationary_candidates_{dataset}.csv", index=False)
    print(cand_df.to_string())
    print("reference, non-quiet windows: median std|a| %.3f m/s^2, median mean|w| %.3f rad/s" % (
        np.nanmedian(a_std_win[walking]), np.nanmedian(w_mean_win[walking])))

    # ---- sensitivity of the detected intervals to the three thresholds ----
    sens = []
    for a in [0.15, 0.20, 0.30]:
        for w in [0.06, 0.08, 0.12]:
            c, _, _, _ = find_candidates(t, acc_norm, gyr_norm, a, w, G_TOL)
            sens.append([a, w, len(c), round(sum(e - s for s, e in c), 2), "; ".join("%.1f-%.1f" % (s, e) for s, e in c)])
    sens = pd.DataFrame(sens, columns=["A_STD", "W_MEAN", "n_intervals", "total_duration_s", "intervals_s"])
    sens.to_csv(f"{out_dir}/stationary_threshold_sensitivity.csv", index=False)
    print(sens.to_string())

    # ---- ZUPT runs on the attitude-aided integration (raw and calibrated acceleration, same mask) ----
    att = importlib.import_module("06_attitude_aided")
    ros = pd.read_csv(f"data/{dataset}/imu_ros.csv")
    _, _, R_seq = att.device_attitude(ros)
    R_mat = R_seq.as_matrix()
    dt = np.diff(raw["timestamp_ns"].to_numpy(dtype=np.int64)) / 1e9
    mask = np.zeros(len(t), dtype=bool)
    for s, e in cands:
        mask[(t >= s) & (t <= e)] = True
    print("ZUPT samples: %d of %d (%.1f s)" % (mask.sum(), len(t), mask.sum() * 0.01))
    heading = np.unwrap(np.arctan2(R_mat[:, 1, 0], R_mat[:, 0, 0]))
    for name, d in [("Z1_ATT_ZUPT_raw", raw), ("Z2_ATT_ZUPT_calibrated", cal)]:
        f_body = d[["ax", "ay", "az"]].to_numpy()
        p, v, v_before = att.integrate_with_attitude(dt, f_body, R_mat, zupt_mask=mask)
        out = pd.DataFrame({"time_s": t, "x": p[:, 0], "y": p[:, 1], "z": p[:, 2], "vx": v[:, 0], "vy": v[:, 1], "vz": v[:, 2],
                            "speed_horizontal": np.hypot(v[:, 0], v[:, 1]), "heading_rad": heading, "zupt_active": mask})
        out.to_csv(f"{out_dir}/{name}.csv", index=False)
        # velocity just before each reset block: how much velocity error had accumulated since the previous reset
        first = [k for k in range(len(t)) if mask[k] and (k == 0 or not mask[k - 1])]
        print(name, "end x,y,z = %.2f, %.2f, %.2f m" % (p[-1, 0], p[-1, 1], p[-1, 2]),
              "| speed before reset at block starts [m/s]:", ["%.2f" % np.linalg.norm(v_before[k]) for k in first])
