# Production functions for all motion-model versions. Used by run_record.py and tested by test_imucore.py.
# Conventions: b = body (IMU) frame, w = gravity-aligned frame (Z up). R[k] rotates body -> w. Units m, s, rad.
# Quaternions are (x, y, z, w) body->world as published in /imu/data (verified in earlier checks).
import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation

G = 9.81255
G_VEC = np.array([0.0, 0.0, -G])
# A1 parameters (Group14 device only; not applied to other devices)
A1 = {"ba": np.array([-0.0253, 0.0546, 0.0125]), "sa": np.array([156e-6, -582e-6, 58e-6]),
      "bg": np.array([-0.00503, -0.00037, -0.00287]), "sg": np.zeros(3)}
# fixed IMU-only detection rules (set once from the Group14/D2 data, not re-tuned for any other record)
RULE_STRICT = dict(a_std=0.20, w_mean=0.08, g_tol=0.30)     # rest candidates used for ZUPT / end constraint / residual checks
RULE_LOOSE = dict(a_std=0.30, w_mean=0.12, g_tol=0.30)      # start-of-record candidate used only for the initial tilt
WIN, MIN_DUR, MARGIN = 100, 2.0, 0.5


# ---------------------------------------------------------------- time and calibration
def host_dt(stamp_ns):
    return np.diff(np.asarray(stamp_ns, dtype=np.int64)) / 1e9


def device_dt(stamp_ns, tref):
    # Interval dt from /imu/time_ref (device sample clock). tref rows are matched to IMU samples by identical header stamp.
    # An interval whose two ends do not both have a device time takes the median device step (regular counter, see report).
    stamp_ns = np.asarray(stamp_ns, dtype=np.int64)
    dev = pd.Series(tref["time_ref_ns"].to_numpy(dtype=np.int64), index=tref["stamp_ns"].to_numpy(dtype=np.int64))
    if dev.index.has_duplicates:
        raise ValueError("duplicate time_ref header stamps")
    d = dev.reindex(stamp_ns).to_numpy(dtype=float)           # NaN where an IMU sample has no device time
    dt = np.diff(d) / 1e9
    valid = np.isfinite(dt)
    if not valid.any() or np.any(dt[valid] <= 0):
        raise ValueError("device time is not strictly increasing")
    dt[~valid] = np.median(dt[valid])
    return dt, int((~valid).sum())


def calibrate(acc, gyr, p):
    return (acc - p["ba"]) / (1 + p["sa"]), (gyr - p["bg"]) / (1 + p["sg"])


# ---------------------------------------------------------------- attitude helpers
def tilt_from_specific_force(f_mean):
    # R0 = Ry(pitch) Rx(roll) (heading 0) such that R0 @ f_mean points along +Z: f_body = g [-sin p, sin r cos p, cos r cos p]
    f = np.asarray(f_mean, dtype=float)
    roll = np.arctan2(f[1], f[2])
    pitch = np.arctan2(-f[0], np.hypot(f[1], f[2]))
    return Rotation.from_euler("ZYX", [0.0, pitch, roll]).as_matrix()


def initial_attitude_from_quaternion(q0):
    # roll and pitch of the first device quaternion, heading set to 0
    yaw, pitch, roll = Rotation.from_quat(q0).as_euler("ZYX")
    return Rotation.from_euler("ZYX", [0.0, pitch, roll]).as_matrix()


def device_attitude(q):
    # body->world from the quaternion of every sample; world frame rotated about Z so that the initial heading is 0
    R_dev = Rotation.from_quat(q)
    yaw0 = R_dev[0].as_euler("ZYX")[0]
    return (Rotation.from_euler("z", -yaw0) * R_dev).as_matrix()


def gyro_attitude(dt, omega, R0):
    # R[k+1] = R[k] Exp(omega[k] dt[k])  (left-endpoint rate)
    n = len(dt) + 1
    dR = Rotation.from_rotvec(omega[:n - 1] * dt[:, None]).as_matrix()
    R = np.zeros((n, 3, 3))
    R[0] = R0
    for k in range(n - 1):
        R[k + 1] = R[k] @ dR[k]
    return R


def heading_of(R):
    return np.unwrap(np.arctan2(R[:, 1, 0], R[:, 0, 0]))


def tilt_difference_deg(R_a, R_b):
    # angle between the world-up direction expressed in the body frame by two attitude sequences
    ua = np.einsum("nji,j->ni", R_a, [0, 0, 1])
    ub = np.einsum("nji,j->ni", R_b, [0, 0, 1])
    return np.degrees(np.arccos(np.clip((ua * ub).sum(axis=1), -1, 1)))


# ---------------------------------------------------------------- 2D constant velocity (fixed speed 1 m/s is an assumption)
def heading_body_gz(dt, gz):
    # ORIGINAL: psi[k+1] = psi[k] + gz[k] dt[k]  (body z rate; equals the horizontal heading rate only if the device is level)
    psi = np.zeros(len(dt) + 1)
    for k in range(len(dt)):
        psi[k + 1] = psi[k] + gz[k] * dt[k]
    return psi


def heading_tilt_aware(dt, omega, R0):
    # CORRECTED: psi[k+1] = psi[k] + (R[k] omega[k])_z dt[k], with R tracked by gyro integration from the initial tilt R0.
    # (R omega)_z = (sin(roll) q + cos(roll) r)/cos(pitch) in Euler terms; the matrix form has no singularity at pitch = 90 deg.
    R = gyro_attitude(dt, omega, R0)
    rate_z = np.einsum("ni,ni->n", R[:-1, 2, :], omega[:len(dt)])         # third row of R dotted with omega = world-vertical rate
    psi = np.zeros(len(dt) + 1)
    for k in range(len(dt)):
        psi[k + 1] = psi[k] + rate_z[k] * dt[k]
    return psi, R


def cv_positions(dt, psi, speed=1.0, rest_mask=None):
    # v[k] = speed [cos psi, sin psi]; rest_mask[k] True -> v[k] = 0 (stop-go version, only for supported rest windows)
    n = len(dt) + 1
    v = np.zeros((n, 2))
    v[:, 0], v[:, 1] = speed * np.cos(psi), speed * np.sin(psi)
    if rest_mask is not None:
        v[rest_mask] = 0.0
    p = np.zeros((n, 2))
    for k in range(n - 1):
        p[k + 1] = p[k] + v[k] * dt[k]
    return p, v


# ---------------------------------------------------------------- 2D acceleration
def integrate_2d_acc_original(dt, gz, ax, ay):
    # ORIGINAL: body ax, ay rotated by psi (gz integration), no gravity handling, no tilt handling
    n = len(dt) + 1
    psi = heading_body_gz(dt, gz)
    p, v = np.zeros((n, 2)), np.zeros((n, 2))
    for k in range(n - 1):
        R2 = np.array([[np.cos(psi[k]), -np.sin(psi[k])], [np.sin(psi[k]), np.cos(psi[k])]])
        a = R2 @ np.array([ax[k], ay[k]])
        v[k + 1] = v[k] + a * dt[k]
        p[k + 1] = p[k] + v[k] * dt[k] + 0.5 * a * dt[k] ** 2
    return psi, p, v


# ---------------------------------------------------------------- generic inertial integration (3D, and the tilt-compensated 2D-ACC)
def integrate_world(dt, f_body, R_seq, v0=(0.0, 0.0, 0.0), rest_mask=None, bias_world=(0.0, 0.0, 0.0)):
    # a_w[k] = R[k] f_body[k] + g - bias_world;  v[k+1] = v[k] + a dt;  p[k+1] = p[k] + v[k] dt + 0.5 a dt^2
    # rest_mask[k] True: ZUPT, v[k] := 0 and the state is held. The 2D-ACC tilt-compensated version is the X/Y part of this SAME
    # computation (2D-ACC is a horizontal projection of it, not a separate algorithm).
    n = len(dt) + 1
    p, v = np.zeros((n, 3)), np.zeros((n, 3))
    v[0] = v0
    bias_world = np.asarray(bias_world, dtype=float)
    for k in range(n - 1):
        a = R_seq[k] @ f_body[k] + G_VEC - bias_world
        if rest_mask is not None and rest_mask[k]:
            v[k] = 0.0
            a = np.zeros(3)
        v[k + 1] = v[k] + a * dt[k]
        p[k + 1] = p[k] + v[k] * dt[k] + 0.5 * a * dt[k] ** 2
    if rest_mask is not None and rest_mask[n - 1]:
        v[n - 1] = 0.0
    return p, v


def estimate_bias_world(t, v, mask):
    # least squares through the origin of v_uncorrected(t) = b t over the window samples (assumes rest in the window, v(0) = 0)
    if mask.sum() < 10:
        raise ValueError("too few samples in the constraint window")
    return (t[mask, None] * v[mask]).sum(axis=0) / (t[mask] ** 2).sum()


# ---------------------------------------------------------------- rest windows
def quiet_flags(acc_norm, gyr_norm, a_std, w_mean, g_tol):
    s = pd.Series(acc_norm).rolling(WIN, center=True, min_periods=WIN)
    std, mean = s.std().to_numpy(), s.mean().to_numpy()
    wm = pd.Series(gyr_norm).rolling(WIN, center=True, min_periods=WIN).mean().to_numpy()
    q = (std < a_std) & (wm < w_mean) & (np.abs(mean - G) < g_tol)      # NaN windows give False
    valid = np.where(np.isfinite(std))[0]
    if len(valid) == 0:
        return np.zeros(len(acc_norm), dtype=bool)
    q[:valid[0]] = q[valid[0]]                                           # rolling windows are undefined at the edges: copy the nearest value
    q[valid[-1] + 1:] = q[valid[-1]]
    return q


def runs_of(t, mask, min_dur=MIN_DUR, margin=MARGIN):
    out, st = [], None
    for k in range(len(t)):
        if mask[k] and st is None:
            st = k
        if (not mask[k] or k == len(t) - 1) and st is not None:
            en = k if mask[k] else k - 1
            if t[en] - t[st] >= min_dur and t[en] - t[st] > 2 * margin:
                out.append((t[st] + margin, t[en] - margin))
            st = None
    return out


def find_windows(t, acc_norm, gyr_norm, rule):
    # Rest CANDIDATES from the IMU alone (low motion; zero velocity is not proven). Returns a list of (start_s, end_s).
    return runs_of(t, quiet_flags(acc_norm, gyr_norm, **rule))


def mask_of(t, windows):
    m = np.zeros(len(t), dtype=bool)
    for s, e in windows:
        m |= (t >= s) & (t <= e)
    return m
