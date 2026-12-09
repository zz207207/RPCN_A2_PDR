# Step 4: metrics. No ATE/RPE (no continuous reference). Unconfirmed references -> "N/A".
import os
import numpy as np
import pandas as pd

dataset = "D2"
# D2 was not collected by us: whether the route is closed, whether start/end heading and height
# are equal is NOT confirmed. So closure numbers are estimated displacements, not verified errors.
closure_confirmed = False

experiments = [("E1", "2D-CV", "raw", "E1_2D_CV_raw"), ("E2", "2D-CV", "calibrated", "E2_2D_CV_calibrated"),
               ("E3", "2D-ACC", "raw", "E3_2D_ACC_raw"), ("E4", "2D-ACC", "calibrated", "E4_2D_ACC_calibrated"),
               ("E5", "3D-INS", "raw", "E5_3D_INS_raw"), ("E6", "3D-INS", "calibrated", "E6_3D_INS_calibrated")]

intervals = pd.read_csv(f"data/evaluation_intervals.csv")
intervals = intervals[intervals["dataset"] == dataset]
# only confirmed intervals with a numeric reference are used for metrics
# pandas reads "N/A" as NaN, so the reference must be tested with isfinite, not with a string compare
ok = intervals["confirmed"].astype(str).str.lower() == "true"
reference = pd.to_numeric(intervals["reference_value"], errors="coerce")
turns = intervals[ok & (intervals["event_type"] == "turn") & np.isfinite(reference)]
stats = intervals[ok & (intervals["event_type"] == "stationary")]
if np.any(stats["end_s"].to_numpy() - stats["start_s"].to_numpy() <= 0):
    raise ValueError("a confirmed stationary interval has zero or negative duration - fix evaluation_intervals.csv")
# remove the per-interval output of an earlier run, so it cannot be mistaken for current results
if len(turns) == 0 and len(stats) == 0 and os.path.exists(f"results/{dataset}/interval_results.csv"):
    os.remove(f"results/{dataset}/interval_results.csv")


def wrap(angle):
    return (angle + np.pi) % (2 * np.pi) - np.pi


def index_at(time_s, t):
    return int(np.argmin(np.abs(time_s - t)))


rows = []
interval_rows = []
for exp_id, model, calib, name in experiments:
    tr = pd.read_csv(f"results/{dataset}/{name}.csv")
    t = tr["time_s"].to_numpy()
    x, y, z = tr["x"].to_numpy(), tr["y"].to_numpy(), tr["z"].to_numpy()
    vx, vy, vz = tr["vx"].to_numpy(), tr["vy"].to_numpy(), tr["vz"].to_numpy()
    heading = tr["heading_rad"].to_numpy()          # continuous (unwrapped) heading, rad
    is3d = model == "3D-INS"

    # Metric 1: horizontal closure distance (estimated end-point displacement), m
    D_xy = np.sqrt((x[-1] - x[0]) ** 2 + (y[-1] - y[0]) ** 2)
    # Metric 2: heading closure and total (unwrapped) heading change, deg
    heading_closure = abs(wrap(heading[-1] - heading[0]))
    total_heading_change = heading[-1] - heading[0]
    # Metric 6: vertical closure distance (3D only)
    D_z = abs(z[-1] - z[0]) if is3d else "N/A"

    # Metric 3: turning-angle RMSE over confirmed turns
    turn_RMSE = "N/A"
    if len(turns) > 0:
        errors = []
        for _, r in turns.iterrows():
            est = heading[index_at(t, r["end_s"])] - heading[index_at(t, r["start_s"])]
            ref = np.radians(float(r["reference_value"]))
            errors.append(wrap(est - ref))
            interval_rows.append([exp_id, r["event_id"], "turn", r["start_s"], r["end_s"], np.degrees(est), float(r["reference_value"]), np.degrees(wrap(est - ref))])
        turn_RMSE = np.degrees(np.sqrt(np.mean(np.array(errors) ** 2)))

    # Metrics 4 and 5: stationary velocity RMSE and position drift over confirmed stationary intervals
    vel_RMSE = vel_h_RMSE = drift_mean = drift_h_mean = rate_mean = "N/A"
    if len(stats) > 0:
        mask = np.zeros(len(t), dtype=bool)
        drifts, drifts_h, rates = [], [], []
        for _, r in stats.iterrows():
            i0, i1 = index_at(t, r["start_s"]), index_at(t, r["end_s"])
            if i1 <= i0:
                raise ValueError("stationary interval %s has no samples between start and end" % r["event_id"])
            mask[i0:i1 + 1] = True
            dx, dy = x[i1] - x[i0], y[i1] - y[i0]
            dz = (z[i1] - z[i0]) if is3d else 0.0
            D_static = np.sqrt(dx ** 2 + dy ** 2 + dz ** 2)
            D_static_h = np.sqrt(dx ** 2 + dy ** 2)
            duration = t[i1] - t[i0]
            drifts.append(D_static); drifts_h.append(D_static_h); rates.append(D_static / duration)
            interval_rows.append([exp_id, r["event_id"], "stationary", r["start_s"], r["end_s"], D_static, D_static_h, D_static / duration])
        speed_h = np.sqrt(vx[mask] ** 2 + vy[mask] ** 2)
        speed = np.sqrt(vx[mask] ** 2 + vy[mask] ** 2 + vz[mask] ** 2) if is3d else speed_h
        vel_RMSE = np.sqrt(np.mean(speed ** 2))
        vel_h_RMSE = np.sqrt(np.mean(speed_h ** 2))
        drift_mean, drift_h_mean, rate_mean = np.mean(drifts), np.mean(drifts_h), np.mean(rates)

    rows.append({"dataset": dataset, "experiment": exp_id, "model": model, "calibration": calib,
                 "D_xy_m": D_xy, "heading_closure_deg": np.degrees(heading_closure),
                 "total_heading_change_deg": np.degrees(total_heading_change),
                 "turn_RMSE_deg": turn_RMSE, "n_confirmed_turns": len(turns),
                 "static_velocity_RMSE_mps": vel_RMSE, "static_horizontal_velocity_RMSE_mps": vel_h_RMSE,
                 "static_drift_m": drift_mean, "static_horizontal_drift_m": drift_h_mean,
                 "static_drift_rate_mps": rate_mean, "D_z_m": D_z, "n_confirmed_stationary": len(stats),
                 "closure_reference_confirmed": closure_confirmed})

metrics = pd.DataFrame(rows)
metrics.to_csv("results/metrics.csv", index=False)

# per-interval results (only exist when intervals are confirmed)
# turn rows: value1 = estimated turn [deg], value2 = reference [deg], value3 = error [deg]
# stationary rows: value1 = D_static [m], value2 = horizontal D_static [m], value3 = drift rate [m/s]
if len(interval_rows) > 0:
    pd.DataFrame(interval_rows, columns=["experiment", "event_id", "event_type", "start_s", "end_s",
                 "value1", "value2", "value3"]).to_csv(f"results/{dataset}/interval_results.csv", index=False)

# ---- Metric 7: calibration improvement (raw vs calibrated), one row per model x metric ----
metric_names = [("D_xy_m", closure_confirmed), ("heading_closure_deg", closure_confirmed), ("turn_RMSE_deg", True),
                ("static_velocity_RMSE_mps", True), ("static_horizontal_velocity_RMSE_mps", True),
                ("static_drift_m", True), ("static_horizontal_drift_m", True), ("static_drift_rate_mps", True),
                ("D_z_m", closure_confirmed)]
comp = []
for model in ["2D-CV", "2D-ACC", "3D-INS"]:
    raw_row = metrics[(metrics["model"] == model) & (metrics["calibration"] == "raw")].iloc[0]
    cal_row = metrics[(metrics["model"] == model) & (metrics["calibration"] == "calibrated")].iloc[0]
    for m, reference_ok in metric_names:
        e_raw, e_cal = raw_row[m], cal_row[m]
        if e_raw == "N/A" or e_cal == "N/A":
            comp.append([dataset, model, m, "N/A", "N/A", "N/A", "N/A", reference_ok]); continue
        e_raw, e_cal = float(e_raw), float(e_cal)
        reduction = e_raw - e_cal
        percent = reduction / e_raw * 100 if (e_raw != 0 and reference_ok) else "N/A"
        comp.append([dataset, model, m, e_raw, e_cal, reduction, percent, reference_ok])
pd.DataFrame(comp, columns=["dataset", "model", "metric", "raw", "calibrated", "absolute_reduction",
                            "improvement_percent", "reference_confirmed"]).to_csv("results/calibration_comparison.csv", index=False)

pd.set_option("display.width", 250); pd.set_option("display.max_columns", 30)
print(metrics.to_string())
