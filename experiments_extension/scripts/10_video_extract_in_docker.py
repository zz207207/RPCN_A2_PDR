# Runs INSIDE the course ROS container (python3, rosbag, numpy, cv2). Bag mounted read-only.
# Reads /usb_cam_external/image_raw of D2, writes per-frame motion (mean abs difference of consecutive downsampled gray
# frames) and PNG frames near the start and end of the recording. Times are relative to the FIRST IMU header stamp
# (assumes camera and IMU header stamps share one clock; latency between them is unknown).
import numpy as np
import cv2
import rosbag

t0_ns = 1796053129836304243                       # first /imu/data header stamp of D2 (imu_raw.csv, timestamp_ns[0])
bag = rosbag.Bag("/bags/_202611301638.46.bag")
times, motion, prev = [], [], None
want = list(range(1, 11)) + list(range(150, 164))  # seconds after the first IMU sample
best = {}
for _, msg, _ in bag.read_messages(topics=["/usb_cam_external/image_raw"]):
    t = (msg.header.stamp.to_nsec() - t0_ns) / 1e9
    img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)    # rgb8
    gray = img[::8, ::8].astype(np.float32).mean(axis=2)
    motion.append(np.abs(gray - prev).mean() if prev is not None else np.nan)
    prev = gray
    times.append(t)
    for w in want:                                  # keep the frame closest to each wanted second
        if w not in best or abs(t - w) < abs(best[w][0] - w):
            best[w] = (t, img[::2, ::2, ::-1].copy())    # BGR for cv2.imwrite
np.savetxt("/out/video_motion.csv", np.c_[times, motion], delimiter=",", header="t_rel_first_imu_s,mean_abs_frame_diff", comments="")
for w, (t, im) in best.items():
    cv2.imwrite("/out/frames/frame_%03d_t%07.2f.png" % (w, t), im)
print("frames:", len(times), " saved PNG:", len(best))
