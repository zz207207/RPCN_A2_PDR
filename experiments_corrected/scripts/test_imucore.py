# Tests of the PRODUCTION functions in imucore.py. Exit code 1 if any test fails (or raises). Run: python scripts/test_imucore.py
import sys, os
import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation
sys.path.insert(0, os.path.dirname(__file__))
import imucore as ic

results = []


def check(name, expected, got, tol, note=""):
    expected, got = np.atleast_1d(expected).astype(float), np.atleast_1d(got).astype(float)
    err = float(np.max(np.abs(expected - got)))
    results.append([name, err, tol, err <= tol, note])


def check_true(name, cond, note=""):
    results.append([name, 0.0 if cond else 1.0, 0.0, bool(cond), note])


def raises(name, fn):
    try:
        fn()
        results.append([name, 1.0, 0.0, False, "no exception raised"])
    except ValueError:
        results.append([name, 0.0, 0.0, True, "ValueError as required"])


d2 = pd.read_csv("data/D2/imu.csv")
dt_real = ic.host_dt(d2["stamp_ns"])[:1500]            # irregular real D2 time steps (4-15 ms)
N = len(dt_real) + 1
T = dt_real.sum()
I3 = np.tile(np.eye(3), (N, 1, 1))
g = ic.G

# 1 static level
p, v = ic.integrate_world(dt_real, np.tile([0, 0, g], (N, 1)), I3)
check("static level: position/velocity zero", np.zeros(6), np.r_[p[-1], v[-1]], 1e-9)
# 2 constant acceleration, irregular dt
a = 0.5
p, v = ic.integrate_world(dt_real, np.tile([a, 0, g], (N, 1)), I3)
check("constant acceleration, irregular dt: x = a T^2/2, v = a T", [0.5 * a * T ** 2, a * T], [p[-1, 0], v[-1, 0]], 1e-9)
# 3 constant velocity
p, v = ic.integrate_world(dt_real, np.tile([0, 0, g], (N, 1)), I3, v0=(1.0, 0.0, 0.0))
check("constant velocity: x = v T", T, p[-1, 0], 1e-9)
# 4 tilted static: tilt compensation keeps still, original 2D-ACC creates false motion (and the size is the predicted one)
roll, pitch = np.radians(10.0), np.radians(-5.0)
R_t = Rotation.from_euler("ZYX", [0.0, pitch, roll]).as_matrix()
f_t = np.tile(R_t.T @ [0.0, 0.0, g], (N, 1))
p, v = ic.integrate_world(dt_real, f_t, np.tile(R_t, (N, 1, 1)))
check("tilted static: 3D / tilt-compensated 2D-ACC position zero", np.zeros(3), p[-1], 1e-9)
psi, p2, v2 = ic.integrate_2d_acc_original(dt_real, np.zeros(N), f_t[:, 0], f_t[:, 1])
check("tilted static: ORIGINAL 2D-ACC false motion = 0.5 |a_xy| T^2", 0.5 * np.hypot(f_t[0, 0], f_t[0, 1]) * T ** 2, np.hypot(*p2[-1]), 1e-9,
      "%.1f m in %.1f s" % (np.hypot(*p2[-1]), T))
check_true("tilted static: original 2D-ACC is clearly wrong (> 10 m)", np.hypot(*p2[-1]) > 10.0)
# 5 initial tilt from specific force
for r_deg, p_deg in [(10, -5), (-25, 30), (3.3, 1.5), (60, -70)]:
    R0 = Rotation.from_euler("ZYX", [0, np.radians(p_deg), np.radians(r_deg)]).as_matrix()
    R_est = ic.tilt_from_specific_force(R0.T @ [0, 0, g])
    check("tilt_from_specific_force roll %d pitch %d" % (r_deg, p_deg), R0.ravel(), R_est.ravel(), 1e-9)
# 6 known rotation about the world vertical with a TILTED device: original heading wrong by cos(tilt), tilt-aware exact
Om = 0.1
for r_deg, p_deg in [(25, 0), (0, 25), (20, -20), (10, 85)]:
    R0 = Rotation.from_euler("ZYX", [0, np.radians(p_deg), np.radians(r_deg)]).as_matrix()
    w_body = R0.T @ [0, 0, Om]                                      # body angular velocity of a rigid rotation about world Z
    omega = np.tile(w_body, (N, 1))
    psi_o = ic.heading_body_gz(dt_real, omega[:, 2])
    psi_c, R = ic.heading_tilt_aware(dt_real, omega, R0)
    check("tilted rotation (roll %d pitch %d): tilt-aware heading = Om T" % (r_deg, p_deg), Om * T, psi_c[-1], 1e-9)
    check("tilted rotation (roll %d pitch %d): original heading = Om T (R0^T z)_z (wrong by tilt)" % (r_deg, p_deg), Om * T * R0[2, 2], psi_o[-1], 1e-9,
          "original %.4f vs true %.4f rad" % (psi_o[-1], Om * T))
# 7 three-axis known angular velocity
w = np.array([0.05, -0.08, 0.10])
R = ic.gyro_attitude(dt_real, np.tile(w, (N, 1)), np.eye(3))
check("constant rotation vector: R = Exp(w T)", Rotation.from_rotvec(w * T).as_matrix().ravel(), R[-1].ravel(), 1e-10)
# 8 circle (2D-CV tilt-aware, level) returns to start
Om, n_c, d_t = 0.1, 6283, 0.01
omega = np.tile([0, 0, Om], (n_c + 1, 1))
psi_c, R = ic.heading_tilt_aware(np.full(n_c, d_t), omega, np.eye(3))
p, v = ic.cv_positions(np.full(n_c, d_t), psi_c)
check("2D-CV circle returns to start (discretisation error)", [0, 0], p[-1], 0.1)
# 9 stop-go
rest = np.zeros(n_c + 1, dtype=bool); rest[1000:2000] = True
p, v = ic.cv_positions(np.full(n_c, d_t), np.zeros(n_c + 1), rest_mask=rest)
check("2D-CV stop-go: 10 s of rest removes 10 m", (n_c - 1000) * d_t, p[-1, 0], 1e-6)
# 10 ZUPT block and bias estimation
mask = np.zeros(N, dtype=bool); mask[400:600] = True
p, v = ic.integrate_world(dt_real, np.tile([a, 0, g], (N, 1)), I3, rest_mask=mask)
check("ZUPT block: position held, velocity zero inside", [0.0, 0.0], [p[600, 0] - p[400, 0], v[500, 0]], 1e-12)
t_s = np.r_[0.0, np.cumsum(dt_real)]
b_true = np.array([0.02, -0.03, 0.01])
p, v = ic.integrate_world(dt_real, np.tile([0, 0, g], (N, 1)), I3, bias_world=-b_true)
b_est = ic.estimate_bias_world(t_s, v, t_s > t_s[-1] - 5)
check("constant bias recovered from end window", b_true, b_est, 1e-9)
p, v = ic.integrate_world(dt_real, np.tile([0, 0, g], (N, 1)), I3, bias_world=b_est - b_true)
check("re-integration with the estimate: back to zero", np.zeros(3), p[-1], 1e-9)
raises("bias estimation with a too small window raises", lambda: ic.estimate_bias_world(t_s, v, t_s > t_s[-1] - 0.05))
# 11 calibration and time stamps
raw_a, raw_g = d2[["ax", "ay", "az"]].to_numpy(), d2[["gx", "gy", "gz"]].to_numpy()
ca, cg = ic.calibrate(raw_a, raw_g, ic.A1)
ref = np.array([(raw_a[1000, i] - ic.A1["ba"][i]) / (1 + ic.A1["sa"][i]) for i in range(3)] + [(raw_g[1000, i] - ic.A1["bg"][i]) for i in range(3)])
check("calibration formula (row 1000)", ref, np.r_[ca[1000], cg[1000]], 1e-12)
# 12 device time: matching, missing sample, bad input
tref = pd.read_csv("data/D2/tref.csv")
dtd, nmiss = ic.device_dt(d2["stamp_ns"], tref)
check("device dt: all 0.01 s, one fallback interval at the missing last device time", [0.01, 1], [dtd.mean(), nmiss], 1e-12)
bad = tref.copy(); bad.loc[5, "time_ref_ns"] = bad.loc[4, "time_ref_ns"]
raises("device time not increasing raises", lambda: ic.device_dt(d2["stamp_ns"], bad))
dup = pd.concat([tref, tref.iloc[[3]]])
raises("duplicate time_ref stamps raise", lambda: ic.device_dt(d2["stamp_ns"], dup))
# 13 rest windows: synthetic record = 20 s walking-like noise + 6 s quiet
rng = np.random.default_rng(0)
t_syn = np.arange(0, 26, 0.01)
acc_n = np.where(t_syn < 20, g + 0.8 * rng.standard_normal(len(t_syn)), g + 0.03 * rng.standard_normal(len(t_syn)))
gyr_n = np.where(t_syn < 20, 0.25 + 0.05 * rng.standard_normal(len(t_syn)), 0.02 + 0.005 * rng.standard_normal(len(t_syn)))
sup = ic.find_windows(t_syn, acc_n, gyr_n, ic.RULE_STRICT)
check_true("rest candidate found at the end only", len(sup) == 1 and sup[0][0] > 20 and abs(sup[0][1] - 26) < 0.6, str(sup))
acc_walk = g + 0.8 * rng.standard_normal(len(t_syn))
acc_mid = np.where((t_syn > 8) & (t_syn < 12), g + 0.03 * rng.standard_normal(len(t_syn)), acc_walk)
gyr_mid = np.where((t_syn > 8) & (t_syn < 12), 0.02, 0.25) + 0 * t_syn
mid = ic.find_windows(t_syn, acc_mid, gyr_mid, ic.RULE_STRICT)
check_true("rest candidate in the middle found", len(mid) == 1 and 8 < mid[0][0] < 9.5 and 10.5 < mid[0][1] < 12, str(mid))
none = ic.find_windows(t_syn, acc_walk, 0.25 + 0 * t_syn, ic.RULE_STRICT)
check_true("no rest candidate: empty list, no crash", none == [] and ic.mask_of(t_syn, none).sum() == 0)
# 14 regression: production functions reproduce the earlier baseline trajectories E1, E3, E5 (D2 raw)
if os.path.exists("../experiments/results/D2/E1_2D_CV_raw.csv"):
    dtv = ic.host_dt(d2["stamp_ns"]); om = raw_g; q0 = d2.loc[0, ["qx", "qy", "qz", "qw"]].to_numpy(float)
    psi = ic.heading_body_gz(dtv, om[:, 2]); p1, _ = ic.cv_positions(dtv, psi)
    e1 = pd.read_csv("../experiments/results/D2/E1_2D_CV_raw.csv")
    check("regression E1 (2D-CV original)", 0.0, np.abs(p1 - e1[["x", "y"]].to_numpy()).max(), 1e-9)
    _, p3, _ = ic.integrate_2d_acc_original(dtv, om[:, 2], raw_a[:, 0], raw_a[:, 1])
    e3 = pd.read_csv("../experiments/results/D2/E3_2D_ACC_raw.csv")
    check("regression E3 (2D-ACC original)", 0.0, np.abs(p3 - e3[["x", "y"]].to_numpy()).max(), 1e-9)
    R = ic.gyro_attitude(dtv, om, ic.initial_attitude_from_quaternion(q0))
    p5, _ = ic.integrate_world(dtv, raw_a, R)
    e5 = pd.read_csv("../experiments/results/D2/E5_3D_INS_raw.csv")
    check("regression E5 (3D-INS original)", 0.0, np.abs(p5 - e5[["x", "y", "z"]].to_numpy()).max(), 1e-6)
else:
    check_true("regression against earlier baseline files", False, "baseline files not found")

res = pd.DataFrame(results, columns=["test", "max_abs_error", "tolerance", "pass", "note"])
os.makedirs("results", exist_ok=True)
res.to_csv("results/test_results.csv", index=False)
pd.set_option("display.width", 250); pd.set_option("display.max_colwidth", 90)
print(res.assign(result=np.where(res["pass"], "PASS", "FAIL"))[["test", "max_abs_error", "tolerance", "result", "note"]].to_string())
n_fail = int((~res["pass"]).sum())
print("FAILED: %d of %d" % (n_fail, len(res)))
sys.exit(1 if n_fail else 0)
