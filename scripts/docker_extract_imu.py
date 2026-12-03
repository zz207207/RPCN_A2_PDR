#!/usr/bin/env python3
"""Runs INSIDE the course Docker image (ROS Noetic, python3-rosbag). Reads the bag directly with the ROS `rosbag` API
(no playback, no subscribers, so no first/last message can be lost to start-up order) and writes /imu/data raw values.
Columns: bag_time_ns (bag record time), header_stamp_ns (msg.header.stamp), rel_time_s, seq, frame_id, ax..gz.
rel_time_s = header stamp minus first header stamp. Values are written with repr() (exact float64 round trip).
Usage: docker_extract_imu.py <bag> <out.csv>"""
import sys, csv, rosbag
bag_path, out = sys.argv[1], sys.argv[2]
with rosbag.Bag(bag_path, 'r') as bag, open(out, 'w', newline='') as f:
    w = csv.writer(f); w.writerow(['bag_time_ns', 'header_stamp_ns', 'rel_time_s', 'seq', 'frame_id', 'ax', 'ay', 'az', 'gx', 'gy', 'gz'])
    t0 = None; n = 0
    for topic, m, t in bag.read_messages(topics=['/imu/data']):
        hs = m.header.stamp.to_nsec()
        t0 = hs if t0 is None else t0
        a, g = m.linear_acceleration, m.angular_velocity
        w.writerow([t.to_nsec(), hs, f'{(hs - t0) * 1e-9:.9f}', m.header.seq, m.header.frame_id,
                    repr(a.x), repr(a.y), repr(a.z), repr(g.x), repr(g.y), repr(g.z)]); n += 1
print('rosbag API: /imu/data messages written:', n)
