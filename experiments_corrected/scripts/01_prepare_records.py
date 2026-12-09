# Collect the exported per-bag CSVs into data/<record>/ (imu.csv, tref.csv, video_motion.csv). No value is changed.
# D2 = Group14 bag _202611301638.46 (device with A1 parameters); G4_* = SURFdrive 'group 4' bags (device identity unknown).
import os, shutil
records = {"D2": "raw_export/_202611301638.46",
           "G4_1613": "../../group4_inspection/extracted/_202611301613.42",
           "G4_1616": "../../group4_inspection/extracted/_202611301616.59",
           "G4_1620": "../../group4_inspection/extracted/_202611301620.11"}
for rec, src in records.items():
    os.makedirs(f"data/{rec}", exist_ok=True)
    for f, out in [("imu.csv", "imu.csv"), ("tref.csv", "tref.csv"), ("video_motion.csv", "video_motion.csv")]:
        shutil.copyfile(f"{src}/{f}", f"data/{rec}/{out}")
    print(rec, os.listdir(f"data/{rec}"))
