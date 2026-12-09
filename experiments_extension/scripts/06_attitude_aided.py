# Stage 1 (extension): attitude-aided integration for D2.
# Same inertial formulas as E5/E6, but R[k] is the DEVICE orientation quaternion of every /imu/data message
# instead of gyro-integrated attitude:
#     a_world[k] = R[k] @ f_body[k] + g,   v[k+1] = v[k] + a dt,   p[k+1] = p[k] + v[k] dt + 0.5 a dt^2
# The device orientation is an internal sensor-fusion result (NOT an independent truth). Gyro data are not used here,
# so this comparison cannot validate the A1 gyroscope calibration; raw and calibrated runs differ only in accel.
# 2D "horizontal" output = the x, y columns of the same 3D calculation (no separate 2D algorithm).
import os
import importlib
import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation

g_world = np.array([0.0, 0.0, -9.81255])   # m/s^2, same value as 03_integrate_imu.py


def integrate_with_attitude(dt, f_body, R_seq, v0=(0.0, 0.0, 0.0), zupt_mask=None, bias_world=(0.0, 0.0, 0.0), bias_body=(0.0, 0.0, 0.0)):
    # R_seq[k]: body -> gravity-aligned frame at sample k.  zupt_mask[k] True: velocity is set to 0 (see 07_zupt.py).
    # bias_world: constant residual acceleration subtracted after gravity compensation (m/s^2, world frame);
    # bias_body: constant accelerometer bias subtracted from f_body before rotation (m/s^2). Both default to 0 (no correction).
    n = len(dt) + 1
    p = np.zeros((n, 3))
    v = np.zeros((n, 3))
    v[0] = v0
    v_before_reset = np.full((n, 3), np.nan)    # velocity just before a zero-velocity reset (diagnostic)
    for k in range(n - 1):
        a_world = R_seq[k] @ (f_body[k] - bias_body) + g_world - bias_world   # rotate to navigation frame, remove gravity (and bias)
        if zupt_mask is not None and zupt_mask[k]:
            v_before_reset[k] = v[k]
            v[k] = 0.0                                        # zero-velocity update
            a_world = np.zeros(3)                             # stationary: no acceleration, state is held
        v[k + 1] = v[k] + a_world * dt[k]                    # velocity update
        p[k + 1] = p[k] + v[k] * dt[k] + 0.5 * a_world * dt[k] ** 2   # position update
    if zupt_mask is not None and zupt_mask[n - 1]:
        v_before_reset[n - 1] = v[n - 1]
        v[n - 1] = 0.0
    return p, v, v_before_reset


def device_attitude(ros):
    # /imu/data orientation is (x, y, z, w). Verified in this script: body->world, unit norm, same message as the IMU sample.
    q = ros[["field.orientation.x", "field.orientation.y", "field.orientation.z", "field.orientation.w"]].to_numpy(dtype=float)
    R_dev = Rotation.from_quat(q)
    yaw0 = R_dev[0].as_euler("ZYX")[0]
    # same horizontal reference as E5/E6: rotate the world frame about Z so that the initial heading is 0
    R_seq = (Rotation.from_euler("z", -yaw0) * R_dev)
    return q, yaw0, R_seq


if __name__ == "__main__":
    dataset = "D2"
    out_dir = f"results/{dataset}_attitude_aided"
    os.makedirs(out_dir, exist_ok=True)
    ros = pd.read_csv(f"data/{dataset}/imu_ros.csv")
    raw = pd.read_csv(f"data/{dataset}/imu_raw.csv")
    cal = pd.read_csv(f"data/{dataset}/imu_calibrated.csv")
    q, yaw0, R_seq = device_attitude(ros)
    R_mat = R_seq.as_matrix()
    t = raw["time_s"].to_numpy()
    dt = np.diff(raw["timestamp_ns"].to_numpy(dtype=np.int64)) / 1e9

    # ---------------- checks of the quaternion use ----------------
    checks = []
    checks.append(["quaternion order", "x,y,z,w (ROS)", "field names orientation.x/y/z/w; scipy from_quat uses x,y,z,w"])
    norms = np.linalg.norm(q, axis=1)
    checks.append(["quaternion norm min/max", "%.7f / %.7f" % (norms.min(), norms.max()), "unit quaternion"])
    # time alignment: orientation is a field of the same sensor_msgs/Imu message -> same header stamp as accel/gyro
    fq_path = "data/D2/filter_quaternion_check.csv"
    checks.append(["time alignment", "same message", "orientation, gyro and accel are fields of one sensor_msgs/Imu message"])
    # rotation direction: body-frame angular rate derived from R[k]^-1 R[k+1] must correlate with the gyro;
    # world-frame rate derived from R[k+1] R[k]^-1 must NOT correlate for x, y (only for the vertical axis)
    Rq = Rotation.from_quat(q)
    w_body = (Rq[:-1].inv() * Rq[1:]).as_rotvec() / dt[:, None]
    w_world = (Rq[1:] * Rq[:-1].inv()).as_rotvec() / dt[:, None]
    gyr = raw[["gx", "gy", "gz"]].to_numpy()
    # quaternion step k->k+1 contains gyro sample k+1 (best lag found by search, one sample)
    corr_body = [np.corrcoef(w_body[:-1, i], gyr[1:-1, i])[0, 1] for i in range(3)]
    corr_world = [np.corrcoef(w_world[:-1, i], gyr[1:-1, i])[0, 1] for i in range(3)]
    checks.append(["corr(gyro, rate from R^-1 R') x,y,z", " ".join("%.3f" % c for c in corr_body), "high -> R(q) is body->world (rotation about body axes)"])
    checks.append(["corr(gyro, rate from R' R^-1) x,y,z", " ".join("%.3f" % c for c in corr_world), "x,y ~0 -> world->body interpretation rejected"])
    # gravity: in the first 3 s and last 5.6 s (candidate quiet windows) R f should be ~[0, 0, +g]
    for lo, hi in [(0.0, 3.0), (158.0, 163.6)]:
        m = (t >= lo) & (t < hi)
        for name, d in [("raw", raw), ("calibrated", cal)]:
            f = d[["ax", "ay", "az"]].to_numpy()[m]
            a_mean = np.einsum("nij,nj->ni", R_mat[m], f).mean(axis=0)
            checks.append(["mean R f, %s, %.1f-%.1f s" % (name, lo, hi), np.array2string(a_mean, precision=3),
                           "|.| = %.4f vs g = 9.81255; gravity sign: +Z up in specific force" % np.linalg.norm(a_mean)])
    checks.append(["device initial yaw removed", "%.2f deg" % np.degrees(yaw0), "world frame rotated about Z so initial heading = 0 (same as E5/E6)"])
    checks = pd.DataFrame(checks, columns=["check", "value", "note"])
    checks.to_csv(f"{out_dir}/attitude_checks.csv", index=False)
    print(checks.to_string())

    # ---------------- integration: raw and calibrated accelerations, SAME attitude sequence ----------------
    heading = np.unwrap(np.arctan2(R_mat[:, 1, 0], R_mat[:, 0, 0]))
    rpy = R_seq.as_euler("xyz")    # extrinsic xyz: R = Rz Ry Rx -> roll, pitch, yaw
    for name, d in [("A1_ATT_raw", raw), ("A2_ATT_calibrated", cal)]:
        f_body = d[["ax", "ay", "az"]].to_numpy()
        p, v, _ = integrate_with_attitude(dt, f_body, R_mat)
        out = pd.DataFrame({"time_s": t, "x": p[:, 0], "y": p[:, 1], "z": p[:, 2], "vx": v[:, 0], "vy": v[:, 1], "vz": v[:, 2],
                            "speed_horizontal": np.hypot(v[:, 0], v[:, 1]), "heading_rad": heading,
                            "roll_rad": rpy[:, 0], "pitch_rad": rpy[:, 1]})
        out.to_csv(f"{out_dir}/{name}.csv", index=False)
        print(name, "end x,y,z = %.2f, %.2f, %.2f m; horizontal end displacement %.2f m" % (p[-1, 0], p[-1, 1], p[-1, 2], np.hypot(p[-1, 0], p[-1, 1])))

    # ---------------- how far does gyro-integrated attitude (E5/E6) drift from the device attitude? ----------------
    # Difference between two estimates, not an error against truth.
    mod = importlib.import_module("03_integrate_imu")
    R_initial = Rotation.from_euler("ZYX", [0.0, *R_seq[0].as_euler("ZYX")[1:]]).as_matrix()
    diff = {"time_s": t}
    for name, d in [("raw", raw), ("cal", cal)]:
        omega = d[["gx", "gy", "gz"]].to_numpy()
        f_body = d[["ax", "ay", "az"]].to_numpy()
        _, _, _, _, _, R_gyro = mod.integrate_3d(dt, omega, f_body, R_initial)
        up_gyro = np.einsum("nji,j->ni", R_gyro, [0, 0, 1])    # world "up" expressed in the body frame
        up_dev = np.einsum("nji,j->ni", R_mat, [0, 0, 1])
        diff["tilt_diff_%s_deg" % name] = np.degrees(np.arccos(np.clip(np.sum(up_gyro * up_dev, axis=1), -1, 1)))
        hg = np.unwrap(np.arctan2(R_gyro[:, 1, 0], R_gyro[:, 0, 0]))
        diff["heading_diff_%s_deg" % name] = np.degrees(hg - heading)
    pd.DataFrame(diff).to_csv(f"{out_dir}/attitude_difference_gyro_vs_device.csv", index=False)
    print("tilt difference gyro vs device at end: raw %.1f deg, cal %.1f deg" % (diff["tilt_diff_raw_deg"][-1], diff["tilt_diff_cal_deg"][-1]))
    print("heading difference at end: raw %.1f deg, cal %.1f deg" % (diff["heading_diff_raw_deg"][-1], diff["heading_diff_cal_deg"][-1]))
    # total (unwrapped) heading change: device orientation vs gyro integration (E5 raw, E6 calibrated). Closure of the route is NOT confirmed.
    print("total heading change [deg]: device %.2f | gyro raw %.2f | gyro calibrated %.2f" % (
        np.degrees(heading[-1] - heading[0]), np.degrees(heading[-1] - heading[0] + np.radians(diff["heading_diff_raw_deg"][-1])),
        np.degrees(heading[-1] - heading[0] + np.radians(diff["heading_diff_cal_deg"][-1]))))
