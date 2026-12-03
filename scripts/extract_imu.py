#!/usr/bin/env python
"""Extract RAW IMU-related topics from a ROS1 bag into CSV (no bias/scale correction, filtering, resampling, gravity removal, integration).
Usage: python scripts/extract_imu.py <bag> <outdir>
Writes into <outdir>: imu_raw.csv (/imu/data six axes), imu_orientation.csv, imu_covariance.csv, imu_acceleration_topic.csv,
imu_angular_velocity_topic.csv, imu_mag.csv, imu_time_ref.csv, imu_temperature.csv, filter_free_acceleration.csv,
filter_quaternion.csv, topic_summary.json.  Timestamps are integer nanoseconds (header stamp and bag record time kept apart)."""
import sys, os, json, csv
from pathlib import Path
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore

ts = get_typestore(Stores.ROS1_NOETIC)
ns = lambda t: t.sec * 1_000_000_000 + t.nanosec

def main(bag, out):
    out = Path(out); out.mkdir(parents=True, exist_ok=True)
    spec = {  # topic -> (file, columns, row-builder over msg)
        '/imu/data': ('imu_raw.csv', ['ax', 'ay', 'az', 'gx', 'gy', 'gz'], lambda m: [m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z, m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z]),
        '/imu/acceleration': ('imu_acceleration_topic.csv', ['ax', 'ay', 'az'], lambda m: [m.vector.x, m.vector.y, m.vector.z]),
        '/imu/angular_velocity': ('imu_angular_velocity_topic.csv', ['gx', 'gy', 'gz'], lambda m: [m.vector.x, m.vector.y, m.vector.z]),
        '/imu/mag': ('imu_mag.csv', ['mx', 'my', 'mz'], lambda m: [m.vector.x, m.vector.y, m.vector.z]),
        '/filter/free_acceleration': ('filter_free_acceleration.csv', ['fax', 'fay', 'faz'], lambda m: [m.vector.x, m.vector.y, m.vector.z]),
        '/filter/quaternion': ('filter_quaternion.csv', ['qx', 'qy', 'qz', 'qw'], lambda m: [m.quaternion.x, m.quaternion.y, m.quaternion.z, m.quaternion.w]),
        '/temperature': ('imu_temperature.csv', ['temperature', 'variance'], lambda m: [m.temperature, m.variance]),
        '/imu/time_ref': ('imu_time_ref.csv', ['time_ref_ns', 'source'], lambda m: [ns(m.time_ref), m.source]),
    }
    extra = {'/imu/data': [  # orientation + covariances written separately from the same messages
        ('imu_orientation.csv', ['qx', 'qy', 'qz', 'qw'], lambda m: [m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w]),
        ('imu_covariance.csv', [f'{n}{i}' for n in ('orientation_cov', 'angvel_cov', 'linacc_cov') for i in range(9)],
         lambda m: list(m.orientation_covariance) + list(m.angular_velocity_covariance) + list(m.linear_acceleration_covariance))]}
    files, writers, counts, frames = {}, {}, {}, {}
    def open_w(fn, cols):
        f = open(out / fn, 'w', newline=''); w = csv.writer(f)
        w.writerow(['bag_time_ns', 'header_stamp_ns', 'rel_time_s', 'seq', 'frame_id'] + cols); files[fn] = f; return w
    first = {}
    with Reader(bag) as r:
        topics = {c.topic: c.msgtype for c in r.connections}
        conns = [c for c in r.connections if c.topic in spec]
        for c in conns:
            writers[(c.topic, 0)] = open_w(spec[c.topic][0], spec[c.topic][1])
            for j, (fn, cols, _) in enumerate(extra.get(c.topic, []), 1): writers[(c.topic, j)] = open_w(fn, cols)
        for c, t, raw in r.messages(connections=conns):   # t = bag record time in ns
            m = ts.deserialize_ros1(raw, c.msgtype)
            h = m.header; hs = ns(h.stamp)
            t0 = first.setdefault(c.topic, hs)
            rel = (hs - t0) * 1e-9
            row = [t, hs, f'{rel:.9f}', h.seq, h.frame_id]
            writers[(c.topic, 0)].writerow(row + [repr(float(v)) if isinstance(v, float) else v for v in spec[c.topic][2](m)])
            for j, (_, _, fn) in enumerate(extra.get(c.topic, []), 1):
                writers[(c.topic, j)].writerow(row + [repr(float(v)) for v in fn(m)])
            counts[c.topic] = counts.get(c.topic, 0) + 1; frames.setdefault(c.topic, set()).add(h.frame_id)
    for f in files.values(): f.close()
    json.dump({'bag': os.path.basename(bag), 'all_topics': topics, 'extracted_counts': counts,
               'frame_ids': {k: sorted(v) for k, v in frames.items()}, 'rel_time_origin': 'first header stamp of each topic'},
              open(out / 'topic_summary.json', 'w'), indent=1)
    print(bag, counts, {k: sorted(v) for k, v in frames.items()})

if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2])
