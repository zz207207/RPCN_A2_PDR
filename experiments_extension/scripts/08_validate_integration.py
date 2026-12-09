# Validation with KNOWN motions (synthetic data on the real D2 timestamp grid), plus checks of extraction and calibration.
# The functions under test are the ones used for the experiments (03_integrate_imu.py and 06_attitude_aided.py).
import importlib
import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation

m3 = importlib.import_module("03_integrate_imu")
m6 = importlib.import_module("06_attitude_aided")
g = 9.81255
rows = []


def check(name, expected, got, tol, note=""):
    expected, got = np.atleast_1d(expected).astype(float), np.atleast_1d(got).astype(float)
    err = float(np.max(np.abs(expected - got)))
    rows.append([name, np.array2string(expected, precision=6), np.array2string(got, precision=6), "%.2e" % err, "%.0e" % tol,
                 "PASS" if err <= tol else "FAIL", note])


raw = pd.read_csv("data/D2/imu_raw.csv")
cal = pd.read_csv("data/D2/imu_calibrated.csv")
ros = pd.read_csv("data/D2/imu_ros.csv")
dt_all = np.diff(raw["timestamp_ns"].to_numpy(dtype=np.int64)) / 1e9      # real, jittery D2 time steps
dt = dt_all[:1000]                                                          # ~10 s
T = dt.sum()
N = len(dt) + 1
I3 = np.eye(3)

# 1. static, level: f = [0, 0, g]
f = np.tile([0.0, 0.0, g], (N, 1))
_, _, _, p, v, _ = m3.integrate_3d(dt, np.zeros((N, 3)), f, I3)
check("1 static level, 3D-INS: position", np.zeros(3), p[-1], 1e-9)
check("1 static level, 3D-INS: velocity", np.zeros(3), v[-1], 1e-9)

# 2. constant acceleration 0.5 m/s^2 along X from rest (level)
a = 0.5
f = np.tile([a, 0.0, g], (N, 1))
_, _, _, p, v, _ = m3.integrate_3d(dt, np.zeros((N, 3)), f, I3)
check("2 const accel, 3D-INS: x = a T^2/2", [0.5 * a * T ** 2, 0, 0], p[-1], 1e-9)
check("2 const accel, 3D-INS: vx = a T", [a * T, 0, 0], v[-1], 1e-9)
_, p2, v2 = m3.integrate_2d_acceleration(dt, np.zeros(N), f[:, 0], f[:, 1])
check("2 const accel, 2D-ACC: x = a T^2/2", [0.5 * a * T ** 2, 0], p2[-1], 1e-9)

# 3. constant velocity 1 m/s (aided integrator with v0) and 2D-CV
f = np.tile([0.0, 0.0, g], (N, 1))
p, v, _ = m6.integrate_with_attitude(dt, f, np.tile(I3, (N, 1, 1)), v0=(1.0, 0.0, 0.0))
check("3 const velocity, attitude-aided: x = v T", [T, 0, 0], p[-1], 1e-9)
psi, x, y, vx, vy = m3.integrate_2d_constant_velocity(dt, np.zeros(N))
check("3 const velocity, 2D-CV: x = 1 m/s * T", [T, 0], [x[-1], y[-1]], 1e-9)

# 4. tilted but static (roll 10 deg, pitch -5 deg): 3D-INS must stay still, 2D-ACC must NOT (negative control)
roll, pitch = np.radians(10.0), np.radians(-5.0)
R_tilt = Rotation.from_euler("ZYX", [0.0, pitch, roll]).as_matrix()
f_tilt = np.tile(R_tilt.T @ [0.0, 0.0, g], (N, 1))                  # accelerometer reads gravity in the tilted body frame
_, _, _, p, v, _ = m3.integrate_3d(dt, np.zeros((N, 3)), f_tilt, R_tilt)
check("4 tilted static, 3D-INS: position", np.zeros(3), p[-1], 1e-6)
_, p2, _ = m3.integrate_2d_acceleration(dt, np.zeros(N), f_tilt[:, 0], f_tilt[:, 1])
expected_2d = 0.5 * np.hypot(f_tilt[0, 0], f_tilt[0, 1]) * T ** 2
check("4 tilted static, 2D-ACC (limitation): |p| = 0.5 |a_xy| T^2 (false motion, not zero)", expected_2d, np.hypot(*p2[-1]), 1e-9,
      "tilt of 11 deg -> %.1f m of false horizontal displacement in %.1f s" % (expected_2d, T))

# 5. known angular rate
w = np.array([0.05, -0.08, 0.10])
R_end = m3.integrate_3d(dt, np.tile(w, (N, 1)), np.tile([0.0, 0.0, g], (N, 1)), I3)[5][-1]
check("5 constant rotation vector, 3D: R = Exp(w T)", Rotation.from_rotvec(w * T).as_matrix().ravel(), R_end.ravel(), 1e-10)
h = m3.integrate_3d(dt, np.tile([0, 0, 0.1], (N, 1)), np.tile([0.0, 0.0, g], (N, 1)), I3)[0]
check("5 gz = 0.1 rad/s, 3D heading = 0.1 T", 0.1 * T, h[-1], 1e-10)
psi = m3.integrate_2d_constant_velocity(dt, np.full(N, 0.1))[0]
check("5 gz = 0.1 rad/s, 2D heading = 0.1 T", 0.1 * T, psi[-1], 1e-10)

# 6. circle: speed 1 m/s, radius 10 m, uniform dt = 0.01 s, one full turn -> must come back to the start
s_circ, r_circ, d_t = 1.0, 10.0, 0.01
Om = s_circ / r_circ
n_circ = int(round(2 * np.pi / Om / d_t))
tt = np.arange(n_circ + 1) * d_t
R_circ = Rotation.from_euler("z", Om * tt).as_matrix()
f_circ = np.tile([0.0, s_circ * Om, g], (n_circ + 1, 1))              # centripetal specific force in body frame (+Y = left)
p, v, _ = m6.integrate_with_attitude(np.full(n_circ, d_t), f_circ, R_circ, v0=(s_circ, 0.0, 0.0))
check("6 circle, attitude-aided: return to start after one turn", [0, 0, 0], p[-1], 0.1, "left-endpoint rule, discretization error")
psi, x, y, _, _ = m3.integrate_2d_constant_velocity(np.full(n_circ, d_t), np.full(n_circ + 1, Om))
check("6 circle, 2D-CV: return to start after one turn", [0, 0], [x[-1], y[-1]], 0.1, "left-endpoint rule, discretization error")

# 7. ZUPT: constant acceleration with a masked block must give v = 0 and no motion inside the block
f = np.tile([a, 0.0, g], (N, 1))
mask = np.zeros(N, dtype=bool)
mask[400:600] = True
p, v, vb = m6.integrate_with_attitude(dt, f, np.tile(I3, (N, 1, 1)), zupt_mask=mask)
check("7 ZUPT block: position unchanged inside block", p[400], p[600], 1e-12)
check("7 ZUPT block: velocity before reset = a t", [a * dt[:400].sum(), 0, 0], vb[400], 1e-9)

# 8. calibration formula and units (independent re-computation with plain loops)
ba = [-0.0253, 0.0546, 0.0125]; sa = [156e-6, -582e-6, 58e-6]; bg = [-0.00503, -0.00037, -0.00287]
worst = 0.0
for k in [0, 1, 500, 8000, 16366]:
    for i, c in enumerate(["ax", "ay", "az"]):
        worst = max(worst, abs((raw[c][k] - ba[i]) / (1 + sa[i]) - cal[c][k]))
    for i, c in enumerate(["gx", "gy", "gz"]):
        worst = max(worst, abs((raw[c][k] - bg[i]) / (1 + 0.0) - cal[c][k]))
check("8 calibration formula, 5 samples x 6 axes", 0.0, worst, 1e-12)
check("8 timestamps/time_s unchanged by calibration", 0.0, np.abs(raw[["timestamp_ns", "time_s"]].to_numpy() - cal[["timestamp_ns", "time_s"]].to_numpy()).max(), 0)
quiet = (raw["time_s"] > 158) & (raw["time_s"] < 163.6)
check("8 units: accel at quiet end ~ 9.8 m/s^2 (not g or mg)", 9.81, np.linalg.norm(raw[["ax", "ay", "az"]][quiet].mean()), 0.05)
turn = (raw["time_s"] > 53.1) & (raw["time_s"] < 55.8)
turn_deg = np.degrees(np.sum(raw["gz"][turn].to_numpy()[:-1] * np.diff(raw["timestamp_ns"][turn].to_numpy()) / 1e9))
check("8 units: gz in rad/s (a ~90 deg turn integrates to ~80 deg; deg/s would give ~1 deg)", 80.0, turn_deg, 15.0, "candidate turn T3, not a reference")

# 9. extraction: values and header stamp
check("9 extraction: timestamp_ns == header.stamp", 0, np.abs(raw["timestamp_ns"].to_numpy() - ros["field.header.stamp"].to_numpy()).max(), 0)
check("9 extraction: bag recording time is NOT used", True, bool((raw["timestamp_ns"].to_numpy() != ros["%time"].to_numpy()).any()), 0)
cols = {"ax": "field.linear_acceleration.x", "ay": "field.linear_acceleration.y", "az": "field.linear_acceleration.z",
        "gx": "field.angular_velocity.x", "gy": "field.angular_velocity.y", "gz": "field.angular_velocity.z"}
check("9 extraction: six channels equal ROS CSV columns", 0.0, max(np.abs(raw[c].to_numpy() - ros[v].to_numpy()).max() for c, v in cols.items()), 1e-12, "tolerance = 1 ulp of CSV float parsing")
check("9 extraction: time_s = (stamp - stamp0)/1e9", 0.0, np.abs(raw["time_s"].to_numpy() - (ros["field.header.stamp"].to_numpy() - ros["field.header.stamp"][0]) / 1e9).max(), 1e-12)

# 10. retrospective bias estimation recovers a KNOWN constant bias and removes it (static device, synthetic)
m12 = importlib.import_module("12_retrospective_bias")
Ns = 3000
dts = dt_all[:Ns - 1]
ts = np.concatenate([[0.0], np.cumsum(dts)])
R_id = np.tile(I3, (Ns, 1, 1))
b_true = np.array([0.02, -0.03, 0.01])
f_s = np.tile([0.0, 0.0, g], (Ns, 1)) + 0.0
p_u, v_u, _ = m6.integrate_with_attitude(dts, f_s, R_id, bias_world=-b_true)   # a_world = +b_true (a residual of +b_true)
check("10 constant world residual: uncorrected position = 0.5 b t^2", 0.5 * b_true * ts[-1] ** 2, p_u[-1], 1e-9)
win = ts > ts[-1] - 5.0                                                         # 'end window' = last 5 s
b_est = m12.estimate_bias_world(ts, v_u, win)
check("10 world-frame bias estimated from end window", b_true, b_est, 1e-9)
p_c, v_c, _ = m6.integrate_with_attitude(dts, f_s, R_id, bias_world=b_est - b_true)  # remove estimate from the biased data
check("10 re-integration with the estimate: position back to 0", np.zeros(3), p_c[-1], 1e-9)
# body-frame bias with a rotating device (yaw rate 0.05 rad/s): M(t) b is recovered
R_rot = Rotation.from_euler("z", 0.05 * ts).as_matrix()
b_body_true = np.array([0.03, -0.02, 0.01])
f_b = np.tile([0.0, 0.0, g], (Ns, 1)) + b_body_true
p_b, v_b, _ = m6.integrate_with_attitude(dts, f_b, R_rot)
Mb = np.zeros((Ns, 3, 3))
for k in range(Ns - 1):
    Mb[k + 1] = Mb[k] + R_rot[k] * dts[k]
b_est_b, cond_b = m12.estimate_bias_body(ts, v_b, Mb, win)
check("10 body-frame bias recovered with rotating device", b_body_true, b_est_b, 1e-9, "cond(M) = %.1f" % cond_b)

res = pd.DataFrame(rows, columns=["test", "expected", "got", "max_abs_error", "tolerance", "result", "note"])
res.to_csv("results/validation/validation_tests.csv", index=False)
pd.set_option("display.width", 250); pd.set_option("display.max_colwidth", 60)
print(res[["test", "max_abs_error", "tolerance", "result", "note"]].to_string())
print("FAILED:", (res["result"] == "FAIL").sum(), "of", len(res))
