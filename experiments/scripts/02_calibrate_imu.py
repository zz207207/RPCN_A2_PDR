# Step 2: apply the A1 calibration (parameters are given, not re-estimated).
#   f_cal     = (f_raw     - ba) / (1 + sa)     per axis, m/s^2
#   omega_cal = (omega_raw - bg) / (1 + sg)     per axis, rad/s
import numpy as np
import pandas as pd

dataset = "D2"

ba = np.array([-0.0253, 0.0546, 0.0125])   # accelerometer bias, m/s^2
sa = np.array([156e-6, -582e-6, 58e-6])    # accelerometer scale-factor error
bg = np.array([-0.00503, -0.00037, -0.00287])  # gyroscope bias, rad/s
sg = np.array([0.0, 0.0, 0.0])             # gyro scale-factor error: NOT estimated in A1, set to 0

raw = pd.read_csv(f"data/{dataset}/imu_raw.csv")
cal = raw.copy()

acc_raw = raw[["ax", "ay", "az"]].to_numpy()
gyr_raw = raw[["gx", "gy", "gz"]].to_numpy()

cal[["ax", "ay", "az"]] = (acc_raw - ba) / (1 + sa)
cal[["gx", "gy", "gz"]] = (gyr_raw - bg) / (1 + sg)
cal.to_csv(f"data/{dataset}/imu_calibrated.csv", index=False)

# ---- simple numerical checks ----
print("same number of rows:", len(raw) == len(cal))
print("timestamps identical:", np.array_equal(raw["timestamp_ns"], cal["timestamp_ns"]),
      np.array_equal(raw["time_s"], cal["time_s"]))
# check one sample by hand (row 1000)
k = 1000
print("row 1000 ax by hand:", (raw.loc[k, "ax"] - ba[0]) / (1 + sa[0]), " in file:", cal.loc[k, "ax"])
print("row 1000 gz by hand:", (raw.loc[k, "gz"] - bg[2]) / (1 + sg[2]), " in file:", cal.loc[k, "gz"])
print("mean(raw - cal) acc:", (acc_raw - cal[["ax", "ay", "az"]].to_numpy()).mean(axis=0))
print("mean(raw - cal) gyr:", (gyr_raw - cal[["gx", "gy", "gz"]].to_numpy()).mean(axis=0))
