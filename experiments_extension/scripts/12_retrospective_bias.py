# Initial-velocity / residual-acceleration analysis and a retrospective constant-bias correction (D2, device-attitude integration).
#
# EXPLICIT ASSUMPTIONS (none is verified by an independent reference):
#   (1) The device is at rest in the END window (IMU quiet AND video quiet, fixed rule below): v_true = 0 there.
#   (2) The device starts at rest: v_true(0) = 0 (evidence moderate, see results/D2_video).
#   (3) The residual acceleration after gravity compensation is CONSTANT:  a_true = R f + g - b.
#       Main version: b constant in the world frame (b_w). Sensitivity version: constant accelerometer bias in the body frame (b_b).
#   Then v_unc(t) = b t over the whole run, so b is estimated from the end-window velocity (least squares through the origin,
#   v_unc(t) = b t) and the WHOLE run is re-integrated with a - b. Only the velocity constraint is used: no position closure,
#   no route shape, no heading correction. raw and calibrated use the same window and the same method.
# This is a retrospective (post-processing) estimate, not a real-time method, and the end-velocity constraint is used by
# construction: a near-zero end velocity after correction is NOT a validation.
import os
import importlib
import numpy as np
import pandas as pd

att = importlib.import_module("06_attitude_aided")
det = importlib.import_module("07_stationary_zupt")
dataset = "D2"
out_dir = f"results/{dataset}_retrospective"
VIDEO_QUIET = 8.0     # mean |frame diff| below this = video quiet (walking median is 12.0; hypothesis: ~2/3 of it)
MARGIN = 0.5          # s added after the last non-quiet sample


def end_window(t, acc_norm, gyr_norm, vt, vdiff):
    # END window = from (last sample that is not [IMU quiet AND video quiet]) + MARGIN to the end of the recording.
    _, _, _, quiet = det.find_candidates(t, acc_norm, gyr_norm, det.A_STD, det.W_MEAN, det.G_TOL)
    quiet = quiet | (t > t[-1] - 0.51)                      # rolling windows are undefined in the last 0.5 s: judged by video only
    k = np.clip(np.searchsorted(vt, t), 1, len(vt) - 1)
    k = np.where(np.abs(vt[k] - t) < np.abs(vt[k - 1] - t), k, k - 1)
    video_quiet = (vdiff < VIDEO_QUIET)[k]
    last_bad = np.where(~(quiet & video_quiet))[0].max()
    return t[last_bad] + MARGIN, t[-1]


def estimate_bias_world(t, v, mask):
    # least squares through the origin of v_unc(t) = b t over the window samples: b = sum(t v) / sum(t^2)   (per axis)
    return (t[mask, None] * v[mask]).sum(axis=0) / (t[mask] ** 2).sum()


def estimate_bias_body(t, v, M, mask):
    # v_unc(t) = M(t) b_b with M(t) = sum_j R[j] dt[j]; stack the three rows of all window samples, solve by least squares
    A = M[mask].reshape(-1, 3)
    y = v[mask].reshape(-1)
    b, *_ = np.linalg.lstsq(A, y, rcond=None)
    return b, np.linalg.cond(M[mask].mean(axis=0))


if __name__ == "__main__":
    os.makedirs(out_dir, exist_ok=True)
    raw = pd.read_csv(f"data/{dataset}/imu_raw.csv")
    cal = pd.read_csv(f"data/{dataset}/imu_calibrated.csv")
    ros = pd.read_csv(f"data/{dataset}/imu_ros.csv")
    vid = pd.read_csv(f"results/{dataset}_video/video_motion.csv")
    t = raw["time_s"].to_numpy()
    dt = np.diff(raw["timestamp_ns"].to_numpy(dtype=np.int64)) / 1e9
    acc_norm = np.linalg.norm(raw[["ax", "ay", "az"]].to_numpy(), axis=1)
    gyr_norm = np.linalg.norm(raw[["gx", "gy", "gz"]].to_numpy(), axis=1)
    _, _, R_seq = att.device_attitude(ros)
    R_mat = R_seq.as_matrix()
    T = t[-1]

    e0, e1 = end_window(t, acc_norm, gyr_norm, vid.iloc[:, 0].to_numpy(), vid.iloc[:, 1].to_numpy())
    cands = pd.read_csv(f"data/stationary_candidates_{dataset}.csv")
    windows = {"E (IMU+video quiet)": (e0, e1), "C1 (IMU only, includes hand in view)": (cands["start_s"].iloc[0], cands["end_s"].iloc[0]),
               "tail 160-end": (160.0, e1)}
    print("end window E = %.2f - %.2f s" % (e0, e1))

    # M(t) for the body-frame variant
    M = np.zeros((len(t), 3, 3))
    for k in range(len(t) - 1):
        M[k + 1] = M[k] + R_mat[k] * dt[k]

    rows_b, rows_contrib, rows_sum, rows_v0, rows_static = [], [], [], [], []
    for kind, d in [("raw", raw), ("calibrated", cal)]:
        f_body = d[["ax", "ay", "az"]].to_numpy()
        p_unc, v_unc, _ = att.integrate_with_attitude(dt, f_body, R_mat)
        # ---- window sensitivity of the estimate ----
        for wname, (lo, hi) in windows.items():
            mask = (t >= lo) & (t <= hi)
            b = estimate_bias_world(t, v_unc, mask)
            rows_b.append([kind, wname, lo, hi, *b, np.linalg.norm(b[:2]), *(0.5 * b * T ** 2)])
        # ---- main version: world-frame constant residual, window E ----
        mask = (t >= e0) & (t <= e1)
        b_w = estimate_bias_world(t, v_unc, mask)
        p_r, v_r, _ = att.integrate_with_attitude(dt, f_body, R_mat, bias_world=b_w)
        # ---- body-frame constant bias (sensitivity) ----
        b_b, cond = estimate_bias_body(t, v_unc, M, mask)
        p_s, v_s, _ = att.integrate_with_attitude(dt, f_body, R_mat, bias_body=b_b)
        # ---- hold-out inside E: estimate on the first half, look at the velocity in the second half ----
        mid = 0.5 * (e0 + e1)
        b_h = estimate_bias_world(t, v_unc, (t >= e0) & (t <= mid))
        late = (t > mid) & (t <= e1)
        v_hold_before = np.linalg.norm(v_unc[late].mean(axis=0))
        v_hold_after = np.linalg.norm((v_unc[late] - t[late, None] * b_h).mean(axis=0))
        # ---- contribution table: initial velocity vs constant residual acceleration (per axis) ----
        for i, ax in enumerate("xyz"):
            rows_contrib.append([kind, ax, v_unc[mask].mean(axis=0)[i], b_w[i], 0.5 * b_w[i] * T ** 2, p_unc[-1, i],
                                 p_unc[-1, i] - 0.5 * b_w[i] * T ** 2, p_r[-1, i]])
        # ---- initial-velocity sensitivity of the retrospective result (v0 error of 0.05 / 0.1 m/s along x or y) ----
        for dv in [-0.1, -0.05, 0.05, 0.1]:
            for i, ax in enumerate("xy"):
                v0 = np.zeros(3); v0[i] = dv
                p_u0, v_u0, _ = att.integrate_with_attitude(dt, f_body, R_mat, v0=v0)
                b0 = estimate_bias_world(t, v_u0, mask)
                p_r0, _, _ = att.integrate_with_attitude(dt, f_body, R_mat, v0=v0, bias_world=b0)
                rows_v0.append([kind, "v0_%s = %+.2f m/s" % (ax, dv), dv * T, np.hypot(p_u0[-1, 0], p_u0[-1, 1]),
                                np.hypot(p_r0[-1, 0], p_r0[-1, 1]), np.hypot(p_r[-1, 0], p_r[-1, 1])])
        # ---- consistency check, NOT used in the fit: residual acceleration measured at rest in the start and end windows ----
        for wname, lo, hi in [("start 0-3 s (near rest, moderate evidence)", 0.0, 3.0), ("end window E", e0, e1)]:
            m = (t >= lo) & (t <= hi)
            res = np.einsum("nij,nj->ni", R_mat[m], f_body[m]).mean(axis=0) + att.g_world
            rows_static.append([kind, wname, *res, np.hypot(res[0], res[1]), *b_w, np.hypot(b_w[0], b_w[1]),
                                np.degrees(np.arccos(np.clip(np.dot(res[:2], b_w[:2]) / (np.linalg.norm(res[:2]) * np.linalg.norm(b_w[:2])), -1, 1)))])
        name_r, name_s = ("R1_RETRO_raw", "S1_RETRO_body_raw") if kind == "raw" else ("R2_RETRO_calibrated", "S2_RETRO_body_calibrated")
        heading = np.unwrap(np.arctan2(R_mat[:, 1, 0], R_mat[:, 0, 0]))
        for nm, p, v, corr_dv, corr_dp in [(name_r, p_r, v_r, np.outer(t, b_w), 0.5 * np.outer(t ** 2, b_w)),
                                           (name_s, p_s, v_s, v_unc - v_s, p_unc - p_s)]:
            pd.DataFrame({"time_s": t, "x": p[:, 0], "y": p[:, 1], "z": p[:, 2], "vx": v[:, 0], "vy": v[:, 1], "vz": v[:, 2],
                          "speed_horizontal": np.hypot(v[:, 0], v[:, 1]), "heading_rad": heading,
                          "corr_dvx": corr_dv[:, 0], "corr_dvy": corr_dv[:, 1], "corr_dvz": corr_dv[:, 2],
                          "corr_dpx": corr_dp[:, 0], "corr_dpy": corr_dp[:, 1], "corr_dpz": corr_dp[:, 2]}).to_csv(f"{out_dir}/{nm}.csv", index=False)
        rows_sum.append([kind, *b_w, np.degrees(np.arcsin(np.linalg.norm(b_w[:2]) / 9.81255)), *b_b, cond,
                         np.hypot(p_unc[-1, 0], p_unc[-1, 1]), np.hypot(p_r[-1, 0], p_r[-1, 1]), np.hypot(p_s[-1, 0], p_s[-1, 1]),
                         abs(p_unc[-1, 2]), abs(p_r[-1, 2]), abs(p_s[-1, 2]),
                         np.linalg.norm(v_unc[late].mean(axis=0)), v_hold_before, v_hold_after])
        print(kind, "b_world", b_w.round(4), "| b_body", b_b.round(4), "cond(M)=%.1f" % cond)
        print("   end horizontal displacement: uncorrected %.1f m -> world-const %.1f m | body-const %.1f m" % (
            np.hypot(*p_unc[-1, :2]), np.hypot(*p_r[-1, :2]), np.hypot(*p_s[-1, :2])))

    pd.DataFrame(rows_b, columns=["accel", "window", "start_s", "end_s", "b_x", "b_y", "b_z", "b_horizontal", "0.5*b_x*T^2", "0.5*b_y*T^2", "0.5*b_z*T^2"]).to_csv(f"{out_dir}/bias_window_sensitivity.csv", index=False)
    pd.DataFrame(rows_contrib, columns=["accel", "axis", "mean_v_in_E_mps", "b_world_mps2", "0.5*b*T^2_m", "uncorrected_end_position_m",
                                        "unexplained_by_constant_b_m", "retro_end_position_m"]).to_csv(f"{out_dir}/contribution_constant_residual.csv", index=False)
    pd.DataFrame(rows_v0, columns=["accel", "initial_velocity_error", "v0*T_m", "uncorrected_horizontal_end_m",
                                   "retro_horizontal_end_m", "retro_horizontal_end_m_with_v0=0"]).to_csv(f"{out_dir}/initial_velocity_sensitivity.csv", index=False)
    pd.DataFrame(rows_sum, columns=["accel", "bw_x", "bw_y", "bw_z", "equiv_tilt_error_deg", "bb_x", "bb_y", "bb_z", "cond_M_body_variant",
                                    "horizontal_end_uncorrected_m", "horizontal_end_world_const_m", "horizontal_end_body_const_m",
                                    "z_end_uncorrected_m", "z_end_world_const_m", "z_end_body_const_m",
                                    "speed_in_late_E_uncorrected", "holdout_speed_before", "holdout_speed_after"]).to_csv(f"{out_dir}/retro_summary.csv", index=False)
    pd.DataFrame(rows_static, columns=["accel", "window (device assumed at rest)", "residual_x", "residual_y", "residual_z", "residual_horizontal",
                                       "b_world_x", "b_world_y", "b_world_z", "b_world_horizontal", "angle_between_horizontal_vectors_deg"]
                 ).to_csv(f"{out_dir}/static_residual_vs_estimated_bias.csv", index=False)
    pd.set_option("display.width", 250); pd.set_option("display.max_columns", 30)
    for f in ["static_residual_vs_estimated_bias"]:
        print("\n" + f); print(pd.read_csv(f"{out_dir}/{f}.csv").round(3).to_string())
