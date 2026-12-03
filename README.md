# RPCN_A2_PDR — Pedestrian Dead Reckoning 数据准备（Group14）

课程：University of Twente，Robotic Perception，Assignment A2。本目录目前**只做数据获取、IMU 提取与质量检查**，没有做 PDR、积分、步态检测、标定或轨迹推算。
课程仓库：https://github.com/vlehtola/slam-course （`RPCN_PART_A2/Assignment.md`）；数据：课程提供的 SURFdrive 分享链接（未在此记录）

## 目录
```
data/raw/          原始 bag（Group_14/、2026ppdgroup14/，共 4 个，7.6 GB，不进 git）
data/processed/    imu_raw.csv（主数据）+ 每个 bag 一个子目录（各类 IMU CSV、topic_summary.json）
scripts/           inspect_remote_bag.py  下载前用 HTTP Range 查看远程 bag 的话题/计数
                   download_group14.sh    断点续传下载（4 个含 IMU 的 bag）
                   extract_imu.py         提取 IMU 话题到 CSV
                   qc_imu.py              质量检查并画图
results/<bag>/     qc.json、imu_raw_overview.png
results/docker_vs_rosbags/  compare.json、jitter.json、jitter_header_vs_bag.png
                   docker_extract_imu.py  （容器内）用 ROS rosbag API 提取 /imu/data
                   run_docker_extract.sh  用课程镜像 rpcna 运行提取（含 rostopic echo -b -p 对照）
                   compare_extractions.py 三种提取的逐行一致性验证 + 采样抖动分析
docs/              DOCKER_EXTRACTION.md（Docker 流程、一致性与抖动结果）、docker_*.txt/log、course_*（课程 Docker 文件副本）、DATA_NOTES.md（数据说明、检查结果、未解决问题）、SHA256SUMS_raw.txt、download.log
.venv/             本项目私有 Python 环境（rosbags、numpy、pandas、matplotlib），不影响全局
```

## 环境
Python 3.14 的项目内 venv；`rosbags` 0.11.11、numpy 2.5.5、pandas 3.1.2、matplotlib 3.11.2。服务器没有 ROS；Docker 存在但未使用。
重建：`python3 -m venv .venv && .venv/bin/pip install rosbags numpy pandas matplotlib`

## 数据格式
`imu_raw.csv` 列：`bag_time_ns, header_stamp_ns, rel_time_s, seq, frame_id, ax, ay, az, gx, gy, gz`。
时间为整数纳秒；加速度、角速度为未修正原始值（按 ROS 约定假设 m/s²、rad/s）。其余文件列定义见 `scripts/extract_imu.py` 头部注释。

## 运行
```bash
# 0 查看远程 bag（可选，不下载）
python3 scripts/inspect_remote_bag.py "https://surfdrive.surf.nl/public.php/webdav/<folder>/<file>.bag" <分享token> <字节数>
# 1 下载
SHARE_TOKEN=<分享token> bash scripts/download_group14.sh
# 2 提取（每个 bag）
.venv/bin/python scripts/extract_imu.py data/raw/Group_14/_202611301638.46.bag data/processed/Group_14__202611301638.46
cp data/processed/Group_14__202611301638.46/imu_raw.csv data/processed/imu_raw.csv
# 3 质量检查与绘图
.venv/bin/python scripts/qc_imu.py data/processed/Group_14__202611301638.46 results/Group_14__202611301638.46
```
详细结果与未解决问题见 `docs/DATA_NOTES.md`。

## Docker + ROS 提取（课程要求）
```bash
git clone https://github.com/vlehtola/slam-course.git && (cd slam-course/RPCN_PART_A2 && docker build . -t rpcna)
bash scripts/run_docker_extract.sh        # -> data/processed/imu_raw_docker.csv、imu_rostopic_echo_p.csv
python scripts/compare_extractions.py     # -> results/docker_vs_rosbags/
```
结果：Docker/ROS 提取与 Python rosbags 提取（`imu_raw.csv`）16367 行逐行完全一致（时间戳、数值位级相同）。详见 `docs/DOCKER_EXTRACTION.md`。
