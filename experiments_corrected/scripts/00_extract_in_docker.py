# Runs INSIDE the course ROS container (python3, rosbag, numpy, cv2). Bags are mounted read-only at /bags.
# For every bag of 'group 4': topic/type/count summary, bag time range, IMU-related topics to CSV, device info
# (/rosout, /diagnostics, /tf_static, camera_info), video frame motion and first/last frames.
# Nothing is filtered, sorted or repaired. Header stamp and bag recording time are both kept (integer ns).
import glob, json, os
import numpy as np
import cv2
import rosbag

OUT = "/out"
bags = sorted(glob.glob("/bags/*.bag"))   # the caller mounts only the wanted bag(s)
summary = {}
for path in bags:
    name = os.path.basename(path)[:-4]
    od = f"{OUT}/{name}"
    os.makedirs(od + "/frames", exist_ok=True)
    bag = rosbag.Bag(path)
    info = bag.get_type_and_topic_info()
    topics = {t: {"type": v.msg_type, "count": v.message_count, "freq_hint": v.frequency} for t, v in info.topics.items()}
    summary[name] = {"file": os.path.basename(path), "size_bytes": os.path.getsize(path), "start_s": bag.get_start_time(),
                     "end_s": bag.get_end_time(), "duration_s": bag.get_end_time() - bag.get_start_time(),
                     "message_count": bag.get_message_count(), "chunks": len(bag._chunks),
                     "topics": topics}
    # ---- IMU-related topics ----
    rows = {"imu": [], "fq": [], "tref": [], "temp": [], "fa": []}
    first_img = None
    last_img = None
    motion, prev = [], None
    dev = {"rosout": [], "diagnostics": [], "tf_static": [], "camera_info": None}
    for topic, msg, t in bag.read_messages():
        tn = t.to_nsec()
        if topic == "/imu/data":
            o, w, a = msg.orientation, msg.angular_velocity, msg.linear_acceleration
            rows["imu"].append([msg.header.seq, msg.header.stamp.to_nsec(), tn, o.x, o.y, o.z, o.w, w.x, w.y, w.z, a.x, a.y, a.z,
                                msg.orientation_covariance[0], msg.angular_velocity_covariance[0], msg.linear_acceleration_covariance[0]])
            if "frame_id" not in summary[name]:
                summary[name]["frame_id"] = msg.header.frame_id
        elif topic == "/filter/quaternion":
            q = msg.quaternion
            rows["fq"].append([msg.header.seq, msg.header.stamp.to_nsec(), tn, q.x, q.y, q.z, q.w])
        elif topic == "/imu/time_ref":
            rows["tref"].append([msg.header.seq, msg.header.stamp.to_nsec(), tn, msg.time_ref.to_nsec(), msg.source])
        elif topic == "/temperature":
            rows["temp"].append([msg.header.stamp.to_nsec(), tn, msg.temperature])
        elif topic == "/filter/free_acceleration":
            rows["fa"].append([msg.header.stamp.to_nsec(), tn, msg.vector.x, msg.vector.y, msg.vector.z])
        elif topic == "/rosout" and len(dev["rosout"]) < 200:
            dev["rosout"].append([tn, msg.name, msg.level, msg.msg])
        elif topic == "/diagnostics" and len(dev["diagnostics"]) < 6:
            dev["diagnostics"].append([[s.name, s.hardware_id, s.message, {kv.key: kv.value for kv in s.values}] for s in msg.status])
        elif topic == "/tf_static" and not dev["tf_static"]:
            dev["tf_static"] = [[tr.header.frame_id, tr.child_frame_id, [tr.transform.translation.x, tr.transform.translation.y, tr.transform.translation.z],
                                 [tr.transform.rotation.x, tr.transform.rotation.y, tr.transform.rotation.z, tr.transform.rotation.w]] for tr in msg.transforms]
        elif topic == "/usb_cam_external/camera_info" and dev["camera_info"] is None:
            dev["camera_info"] = {"width": msg.width, "height": msg.height, "model": msg.distortion_model, "D": list(msg.D), "K": list(msg.K)}
        elif topic == "/usb_cam_external/image_raw":
            img = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
            gray = img[::8, ::8].astype(np.float32).mean(axis=2)
            motion.append([msg.header.stamp.to_nsec(), tn, np.abs(gray - prev).mean() if prev is not None else np.nan])
            prev = gray
            if first_img is None:
                first_img = img[::2, ::2, ::-1].copy()
            last_img = img[::2, ::2, ::-1].copy()
    cols = {"imu": "seq,stamp_ns,bag_time_ns,qx,qy,qz,qw,gx,gy,gz,ax,ay,az,orient_cov0,gyro_cov0,acc_cov0",
            "fq": "seq,stamp_ns,bag_time_ns,qx,qy,qz,qw", "tref": "seq,stamp_ns,bag_time_ns,time_ref_ns,source",
            "temp": "stamp_ns,bag_time_ns,temperature", "fa": "stamp_ns,bag_time_ns,x,y,z"}
    for k, r in rows.items():
        if r:
            with open(f"{od}/{k}.csv", "w") as f:
                f.write(cols[k] + "\n")
                for row in r:
                    f.write(",".join(str(x) if not isinstance(x, float) else repr(x) for x in row) + "\n")
    if motion:
        np.savetxt(f"{od}/video_motion.csv", np.array(motion, dtype=np.float64), delimiter=",", header="stamp_ns,bag_time_ns,mean_abs_frame_diff", comments="", fmt="%d,%d,%.4f")
        cv2.imwrite(f"{od}/frames/first.png", first_img)
        cv2.imwrite(f"{od}/frames/last.png", last_img)
    json.dump(dev, open(f"{od}/device_info.json", "w"), indent=1, default=str)
    summary[name]["n_imu"] = len(rows["imu"])
    print(name, "msgs", summary[name]["message_count"], "imu", len(rows["imu"]), "frames", len(motion), flush=True)
json.dump(summary, open(f"{OUT}/bag_info.json", "w"), indent=1)
