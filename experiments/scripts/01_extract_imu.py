# Step 1: ROS CSV (from rostopic echo -p /imu/data) -> imu_raw.csv
# Units: accel m/s^2, gyro rad/s, time_s relative to first IMU header stamp.
import numpy as np
import pandas as pd

dataset = "D2"
ros = pd.read_csv(f"data/{dataset}/imu_ros.csv")
print("columns:", list(ros.columns)[:6], "...", len(ros.columns), "columns")

# header.stamp is already integer nanoseconds (not split into secs/nsecs)
timestamp_ns = ros["field.header.stamp"].to_numpy(dtype=np.int64)
time_s = (timestamp_ns - timestamp_ns[0]) / 1e9   # integer difference first, then seconds

imu = pd.DataFrame({
    "timestamp_ns": timestamp_ns,
    "time_s": time_s,
    "ax": ros["field.linear_acceleration.x"],
    "ay": ros["field.linear_acceleration.y"],
    "az": ros["field.linear_acceleration.z"],
    "gx": ros["field.angular_velocity.x"],
    "gy": ros["field.angular_velocity.y"],
    "gz": ros["field.angular_velocity.z"],
})
imu.to_csv(f"data/{dataset}/imu_raw.csv", index=False)

# ---- checks (only reported, nothing is removed or repaired) ----
dt_ns = np.diff(timestamp_ns)
values = imu[["ax", "ay", "az", "gx", "gy", "gz"]].to_numpy()
print("samples:", len(imu))
print("missing values:", int(imu.isna().sum().sum()))
print("non-finite values:", int((~np.isfinite(values)).sum()))
print("duplicate timestamps:", int((dt_ns == 0).sum()))
print("non-increasing timestamps:", int((dt_ns <= 0).sum()))
print("dt [s]: min %.6f  mean %.6f  max %.6f" % (dt_ns.min() / 1e9, dt_ns.mean() / 1e9, dt_ns.max() / 1e9))
print("mean sampling rate [Hz]: %.3f" % (1e9 / dt_ns.mean()))
print("dt unique values (first 10):", np.unique(dt_ns)[:10], " n unique:", len(np.unique(dt_ns)))
print("duration [s]: %.3f" % time_s[-1])
print("frame_id:", ros["field.header.frame_id"].unique())
print("first orientation (x,y,z,w):", ros.loc[0, ["field.orientation.x", "field.orientation.y", "field.orientation.z", "field.orientation.w"]].to_numpy())
q = ros[["field.orientation.x", "field.orientation.y", "field.orientation.z", "field.orientation.w"]].to_numpy()
print("quaternion norm: min %.6f max %.6f" % (np.linalg.norm(q, axis=1).min(), np.linalg.norm(q, axis=1).max()))
print("first-sample accel norm: %.4f" % np.linalg.norm(values[0, :3]))
