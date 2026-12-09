# The full metric set of the assignment plan for EVERY version of EVERY record (new baseline + originals + aided + constraint-assisted).
# Metrics: D_xy, heading closure (wrapped) and total heading change, turn RMSE, stationary velocity RMSE, stationary position drift,
# D_z (3D only), and the raw -> A1 calibration comparison. No ATE/RPE (no reference trajectory).
# Interpretation limits: route closure, equal start/end heading/height and every turn/rest interval are NOT confirmed, so D_xy / heading
# closure / D_z are estimated end-point displacements (not closure errors), turn RMSE is N/A, rest-based metrics use the IMU-only rest
# CANDIDATES (hypothesis) and improvement_percent is N/A wherever the reference is unconfirmed (absolute reductions are always given).
import numpy as np
import pandas as pd

records = ["D2", "G4_1613", "G4_1616", "G4_1620"]
wrap = lambda a: (a + np.pi) % (2 * np.pi) - np.pi
ZERO_BY_CONSTRUCTION = {"CV2", "INS_Z"}          # speed set to 0 in rest candidates: their rest-velocity metric is not an outcome
rows = []
for rec in records:
    met = pd.read_csv(f"results/{rec}/metrics.csv")
    win = pd.read_csv(f"results/{rec}/windows.csv")
    win = win[win["rule"].str.startswith("strict")]
    for _, m in met.iterrows():
        d = pd.read_csv(f"results/{rec}/traj/{m['key']}_{m['calibration']}.csv")
        t = d["time_s"].to_numpy()
        x, y, z = d["x"].to_numpy(), d["y"].to_numpy(), d["z"].to_numpy()
        h = d["heading_rad"].to_numpy()
        is3d = np.isfinite(z[-1])
        r = dict(record=rec, key=m["key"], family=m["family"], label=m["label"], calibration=m["calibration"],
                 D_xy_m=float(np.hypot(x[-1] - x[0], y[-1] - y[0])),
                 heading_closure_deg=float(np.degrees(abs(wrap(h[-1] - h[0])))),
                 total_heading_change_deg=float(np.degrees(h[-1] - h[0])),
                 turn_RMSE_deg="N/A (no confirmed turns)",
                 D_z_m=float(abs(z[-1] - z[0])) if is3d else "N/A (2D)")
        sp_h = np.hypot(d["vx"], d["vy"]).to_numpy()
        sp = np.sqrt(d["vx"] ** 2 + d["vy"] ** 2 + d["vz"] ** 2).to_numpy() if is3d else sp_h
        mask = np.zeros(len(t), dtype=bool)
        drifts, drifts_h, rates = [], [], []
        for _, w in win.iterrows():
            i0, i1 = int(np.argmin(np.abs(t - w["start_s"]))), int(np.argmin(np.abs(t - w["end_s"])))
            if i1 <= i0:
                continue
            mask[i0:i1 + 1] = True
            dz = (z[i1] - z[i0]) if is3d else 0.0
            drifts.append(np.sqrt((x[i1] - x[i0]) ** 2 + (y[i1] - y[i0]) ** 2 + dz ** 2)); drifts_h.append(np.hypot(x[i1] - x[i0], y[i1] - y[i0]))
            rates.append(drifts[-1] / (w["end_s"] - w["start_s"]))
        if mask.any():
            r.update(static_velocity_RMSE_mps=float(np.sqrt(np.mean(sp[mask] ** 2))), static_horizontal_velocity_RMSE_mps=float(np.sqrt(np.mean(sp_h[mask] ** 2))),
                     static_drift_m=float(np.mean(drifts)), static_horizontal_drift_m=float(np.mean(drifts_h)), static_drift_rate_mps=float(np.mean(rates)),
                     n_rest_candidates=len(drifts), rest_metrics_note="zero by construction (ZUPT / stop-go)" if m["key"] in ZERO_BY_CONSTRUCTION else "candidate-based (unconfirmed)")
        else:
            r.update(static_velocity_RMSE_mps="N/A", static_horizontal_velocity_RMSE_mps="N/A", static_drift_m="N/A", static_horizontal_drift_m="N/A", static_drift_rate_mps="N/A",
                     n_rest_candidates=0, rest_metrics_note="no rest candidate")
        rows.append(r)
full = pd.DataFrame(rows)
full.to_csv("results/comparison/metrics_full.csv", index=False)

# raw -> A1 calibration comparison, per record, version and metric
metrics = ["D_xy_m", "heading_closure_deg", "D_z_m", "static_velocity_RMSE_mps", "static_horizontal_velocity_RMSE_mps", "static_drift_m", "static_horizontal_drift_m", "static_drift_rate_mps"]
reference_confirmed = False
comp = []
for (rec, key), g in full.groupby(["record", "key"]):
    raw = g[g.calibration == "raw"]; cal = g[g.calibration == "A1"]
    if raw.empty or cal.empty:
        continue
    for mname in metrics:
        a, b = raw[mname].iloc[0], cal[mname].iloc[0]
        if isinstance(a, str) or isinstance(b, str) or not (np.isfinite(a) and np.isfinite(b)):
            comp.append([rec, key, mname, a, b, "N/A", "N/A"]); continue
        red = float(a - b)
        pct = red / a * 100 if (a != 0 and reference_confirmed) else "N/A (reference unconfirmed)"
        comp.append([rec, key, mname, float(a), float(b), red, pct])
comp = pd.DataFrame(comp, columns=["record", "key", "metric", "raw", "A1", "absolute_reduction (raw - A1; negative = worse with A1)", "improvement_percent"])
comp.to_csv("results/comparison/calibration_comparison_full.csv", index=False)

# short markdown summary for the new baseline versions
pd.set_option("display.width", 250); pd.set_option("display.max_columns", 30)
base = full[full.key.isin(["CV1", "ACC1", "INS1", "INS_A"])].copy()
cols = ["record", "key", "calibration", "D_xy_m", "heading_closure_deg", "total_heading_change_deg", "D_z_m", "static_velocity_RMSE_mps", "static_horizontal_drift_m", "n_rest_candidates"]
print(base[cols].round(3).to_string(index=False))
print("rows", len(full), "comparison rows", len(comp))
