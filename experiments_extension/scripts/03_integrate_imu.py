# Step 3: three motion models x {raw, calibrated} = six trajectories for one dataset.
# Frames: b = current IMU body frame, 0 = first IMU frame, w = gravity-aligned navigation frame.
# Time: dt[k] = (timestamp_ns[k+1] - timestamp_ns[k]) / 1e9 from the IMU header stamps.
# N samples -> N-1 intervals -> N output states (state 0 = first IMU sample).
import os
import numpy as np
import pandas as pd
from scipy.spatial.transform import Rotation

dataset = "D2"
g_world = np.array([0.0, 0.0, -9.81255])   # m/s^2, gravity in the gravity-aligned frame


def integrate_2d_constant_velocity(dt, gz):
    # Assumes: planar motion, IMU Z vertical, IMU X forward, speed fixed at 1 m/s, no accelerometer.
    n = len(dt) + 1
    psi = np.zeros(n)          # heading, rad; psi[0] = 0 (X axis = initial forward direction)
    x = np.zeros(n)
    y = np.zeros(n)
    vx = np.zeros(n)
    vy = np.zeros(n)
    for k in range(n - 1):
        vx[k] = np.cos(psi[k]) * 1.0           # body velocity [1, 0] m/s rotated by psi
        vy[k] = np.sin(psi[k]) * 1.0
        psi[k + 1] = psi[k] + gz[k] * dt[k]    # orientation update
        x[k + 1] = x[k] + vx[k] * dt[k]        # position update
        y[k + 1] = y[k] + vy[k] * dt[k]
    vx[n - 1] = np.cos(psi[n - 1])             # last state: velocity from last heading
    vy[n - 1] = np.sin(psi[n - 1])
    return psi, x, y, vx, vy


def integrate_2d_acceleration(dt, gz, ax, ay):
    # Assumes: planar motion, IMU level, roll/pitch ignored, no gravity compensation.
    n = len(dt) + 1
    psi = np.zeros(n)
    p = np.zeros((n, 2))
    v = np.zeros((n, 2))       # initial velocity [0, 0] m/s
    for k in range(n - 1):
        psi[k + 1] = psi[k] + gz[k] * dt[k]                            # orientation update
        R2 = np.array([[np.cos(psi[k]), -np.sin(psi[k])],
                       [np.sin(psi[k]),  np.cos(psi[k])]])
        a_world = R2 @ np.array([ax[k], ay[k]])                        # acceleration in reference frame
        v[k + 1] = v[k] + a_world * dt[k]                              # velocity update
        p[k + 1] = p[k] + v[k] * dt[k] + 0.5 * a_world * dt[k] ** 2    # position update
    return psi, p, v


def integrate_3d(dt, omega, f_body, R_initial):
    # R[k] rotates body-frame vectors into the gravity-aligned navigation frame.
    n = len(dt) + 1
    R = np.zeros((n, 3, 3))
    R[0] = R_initial
    p = np.zeros((n, 3))       # p[0] = 0
    v = np.zeros((n, 3))       # v[0] = 0 (assumption, no static initial phase)
    for k in range(n - 1):
        delta_R = Rotation.from_rotvec(omega[k] * dt[k]).as_matrix()
        R[k + 1] = R[k] @ delta_R                                      # orientation update
        a_world = R[k] @ f_body[k] + g_world                           # rotate + remove gravity
        v[k + 1] = v[k] + a_world * dt[k]                              # velocity update
        p[k + 1] = p[k] + v[k] * dt[k] + 0.5 * a_world * dt[k] ** 2    # position update
    heading = np.unwrap(np.arctan2(R[:, 1, 0], R[:, 0, 0]))
    roll_pitch_yaw = Rotation.from_matrix(R).as_euler("xyz")           # R = Rz(yaw) Ry(pitch) Rx(roll)
    return heading, roll_pitch_yaw[:, 0], roll_pitch_yaw[:, 1], p, v, R


if __name__ == "__main__":   # lets 08_validate_integration.py import the three functions above
    # ---------------- initial attitude for the 3D model (same for raw and calibrated) ----------------
    # Device quaternion of the first /imu/data message (x, y, z, w), assumed body -> ENU (ROS convention).
    # Checked in this project: R(q) @ f_first-seconds is ~[0, 0, +g] -> gravity aligned (see README).
    ros = pd.read_csv(f"data/{dataset}/imu_ros.csv")
    q0 = ros.loc[0, ["field.orientation.x", "field.orientation.y", "field.orientation.z", "field.orientation.w"]].to_numpy(dtype=float)
    yaw0, pitch0, roll0 = Rotation.from_quat(q0).as_euler("ZYX")     # intrinsic Z-Y-X: R = Rz(yaw) Ry(pitch) Rx(roll)
    # keep roll and pitch, set initial horizontal heading to 0
    R_initial = Rotation.from_euler("ZYX", [0.0, pitch0, roll0]).as_matrix()
    print("device first quaternion:", q0)
    print("initial roll %.3f deg, pitch %.3f deg, heading set to 0 (device yaw was %.2f deg)" % (np.degrees(roll0), np.degrees(pitch0), np.degrees(yaw0)))

    os.makedirs(f"results/{dataset}", exist_ok=True)
    experiments = [("E1_2D_CV_raw", "raw"), ("E2_2D_CV_calibrated", "calibrated"),
                   ("E3_2D_ACC_raw", "raw"), ("E4_2D_ACC_calibrated", "calibrated"),
                   ("E5_3D_INS_raw", "raw"), ("E6_3D_INS_calibrated", "calibrated")]

    for name, which in experiments:
        imu = pd.read_csv(f"data/{dataset}/imu_{'raw' if which == 'raw' else 'calibrated'}.csv")
        timestamp_ns = imu["timestamp_ns"].to_numpy(dtype=np.int64)
        time_s = imu["time_s"].to_numpy()
        dt = np.diff(timestamp_ns) / 1e9
        ax, ay, az = imu["ax"].to_numpy(), imu["ay"].to_numpy(), imu["az"].to_numpy()
        gx, gy, gz = imu["gx"].to_numpy(), imu["gy"].to_numpy(), imu["gz"].to_numpy()
        n = len(imu)
        nan = np.full(n, np.nan)   # 2D models do not estimate z / vz -> NaN (not 0)

        if "2D_CV" in name:
            psi, x, y, vx, vy = integrate_2d_constant_velocity(dt, gz)
            out = pd.DataFrame({"time_s": time_s, "x": x, "y": y, "z": nan, "vx": vx, "vy": vy, "vz": nan, "heading_rad": psi})
        elif "2D_ACC" in name:
            psi, p, v = integrate_2d_acceleration(dt, gz, ax, ay)
            out = pd.DataFrame({"time_s": time_s, "x": p[:, 0], "y": p[:, 1], "z": nan,
                                "vx": v[:, 0], "vy": v[:, 1], "vz": nan, "heading_rad": psi})
        else:
            omega = np.column_stack([gx, gy, gz])
            f_body = np.column_stack([ax, ay, az])
            heading, roll, pitch, p, v, R = integrate_3d(dt, omega, f_body, R_initial)
            # position in the first IMU frame: p_first = R_initial.T @ (p_world - p_world[0])
            p_first = (R_initial.T @ (p - p[0]).T).T
            out = pd.DataFrame({"time_s": time_s, "x": p[:, 0], "y": p[:, 1], "z": p[:, 2],
                                "vx": v[:, 0], "vy": v[:, 1], "vz": v[:, 2], "heading_rad": heading,
                                "roll_rad": roll, "pitch_rad": pitch,
                                "x_first": p_first[:, 0], "y_first": p_first[:, 1], "z_first": p_first[:, 2]})
        out.to_csv(f"results/{dataset}/{name}.csv", index=False)
        print(name, "end x,y = %.2f, %.2f m" % (out["x"].iloc[-1], out["y"].iloc[-1]))
