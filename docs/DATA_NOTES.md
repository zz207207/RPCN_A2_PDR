# 数据说明与实验记录（RPCN A2 PDR，Group14）

> 注意：本文件写于最初的提取阶段。其中"Docker 存在但未使用""陀螺单位未独立验证""抖动来源不明"等表述已过时，请以 `README.md`、`docs/DOCKER_EXTRACTION.md`、`results/unit_validation/` 为准。


## 数据来源
- 共享链接（SURFdrive 公共分享，课程提供）：`课程提供的 SURFdrive 分享链接（未在此记录）`，内含 README（"RPCN 2026-2027 assignment bag data"）和各组文件夹，每组 3 个 bag（2–4.5 GB）。
- Group14 对应**两个**文件夹：`Group 14`（采集于 2026-11-30 16:28–17:03）和 `2026ppdgroup14`（2026-11-30 14:28–14:36）。哪个才是本组"官方"数据，链接里没有说明（假设：两个都是本组数据，采集时间不同）。
- 其他组数据未下载。

## 文件清单（只读检查用 HTTP Range，未全量下载）
| 文件夹 | bag | 大小(B) | 时长(s) | IMU 话题 | 是否下载 |
|---|---|---|---|---|---|
| Group 14 | _202611301634.46.bag | 2938971154 | 217.9 | 无 | 否（无 IMU） |
| Group 14 | _202611301638.46.bag | 2113841343 | 163.7 | 有 | **是（主用）** |
| Group 14 | _202611301703.04.bag | 4518729193 | 308.1 | 无 | 否（无 IMU） |
| 2026ppdgroup14 | _202611301428.10.bag | 2020399608 | 137.8 | 有 | 是 |
| 2026ppdgroup14 | _202611301431.19.bag | 1917245829 | 130.5 | 有 | 是 |
| 2026ppdgroup14 | _202611301433.36.bag | 1994010162 | 135.7 | 有 | 是 |

下载后文件大小与服务器列表一致（`docs/SHA256SUMS_raw.txt` 记录校验和）；消息数与 bag 索引一致。

## 动态 vs 静态
- 4 个含 IMU 的 bag 全是**动态行走**数据：加速度模长有周期性步态振荡，陀螺 z 轴有若干次转弯峰（见 `results/*/imu_raw_overview.png`）。
- Group14 的共享数据里**没有静态标定 bag**。课程 README 写明 A1 的标定数据是另行用 MT Manager 记录的 .txt（来源：课程仓库 README，未在服务器验证）。因此 A1 的 bias/scale 需要另外提供。
- 两个无 IMU 的 bag 只有激光、相机、诊断话题。

## Bag 格式
ROS1 bag v2.0。用 Python `rosbags` 读取，没有安装 ROS（服务器无 rosbag；Docker 存在但未使用）。

## 话题（含 IMU 的 bag，7 个 IMU 相关 + 其他）
IMU 相关：`/imu/data` (sensor_msgs/Imu)、`/imu/acceleration`、`/imu/angular_velocity`、`/imu/mag`（geometry_msgs/Vector3Stamped）、`/imu/time_ref` (sensor_msgs/TimeReference)、`/temperature` (sensor_msgs/Temperature)、`/filter/free_acceleration` (Vector3Stamped)、`/filter/quaternion` (QuaternionStamped)。
其他：`/scan0,1,2` (LaserScan)、`/usb_cam_external/{image_raw,camera_info,image_raw/theora}`、`/diagnostics`、`/rosout`、`/rosout_agg`、`/tf_static`、`/hokuyo{0,1,2}/parameter_*`、theora 参数话题。
无 IMU 的 bag 只有后一类。各 bag 的完整话题与计数见 `data/processed/*/topic_summary.json`。

## 坐标系
- IMU frame_id：`imu_link`（`/imu/time_ref` 的 frame_id 为空）。
- `/tf_static`：`imu_link→s0_link` 平移 (0,0,0.08) m、绕 z 轴 −90°；`s0_link→s1_link`、`s0_link→s2_link` 为另两台激光相对 s0 的外参（用 bag 内嵌消息定义解码）。
- 单位：消息未声明单位；按 ROS 约定假设加速度 m/s²、角速度 rad/s。数据中 |a|≈9.85 与此一致，陀螺单位未独立验证。

## 提取规则
- 主六轴来自 `/imu/data`（`linear_acceleration`、`angular_velocity`），写入 `imu_raw.csv`。
- 未做 bias/scale 修正、滤波、重采样、重力补偿或积分。
- 时间：`bag_time_ns`（bag 记录时间）与 `header_stamp_ns`（消息头时间戳）分开保存，均为整数纳秒；`rel_time_s` = 该话题首个 header 时间戳起算的秒数。
- 辅助数据另存：orientation 四元数、协方差、磁力计、温度、time_ref、`/imu/acceleration`、`/imu/angular_velocity`、`/filter/*`。
- 注意：`/imu/data` 的 orientation 与 `/filter/*` 看起来是传感器内置滤波输出，不是原始测量（假设）。`/imu/data` 的三组协方差全为 0（即未提供）。

## 主数据选择
`data/processed/imu_raw.csv` = `Group_14__202611301638.46/imu_raw.csv` 的副本。理由：文件夹名与"Group 14"完全对应，且是该文件夹里唯一含 IMU 的 bag，时长最长。`2026ppdgroup14` 的三个 bag 也已提取，放在各自子目录，可随时切换。

## 数据质量检查结果
完整数值在 `results/<bag>/qc.json`。

| 项目 | 主数据 Group_14 …1638.46 | 其他三个 bag |
|---|---|---|
| 采样点数 | 16367 | 13753 / 13035 / 13554 |
| 时长(s) | 163.66 | 137.52 / 130.34 / 135.53 |
| 平均频率(Hz) | 100.00 | 100.00 |
| 相邻间隔 header：均值/标准差/最小/最大(ms) | 10.00 / 0.49 / 4.28 / 15.26 | 标准差 0.55–0.58，最小 4.2，最大 14.2–15.8 |
| NaN、重复时间戳、非单调、seq 跳变 | 0 / 0 / 0 / 0 | 全部 0 |
| 间隔 >1.5×中位数 的次数 | 2 | 6 / 0 / 3 |
| 间隔 >3×中位数 | 0 | 0 |
| \|a\| 均值/标准差(m/s²) | 9.854 / 0.516 | 9.85 左右 / 0.58–0.63 |
| 静态阶段（启发式） | 开头 0 s，结尾 6 s | 开头 6/5/2 s，结尾 0/3/1 s |

主数据六轴统计（均值 / 标准差 / 最小 / 最大）：
ax −0.071 / 0.589 / −3.175 / 2.015；ay −0.215 / 0.556 / −2.600 / 2.470；az 9.817 / 0.523 / 7.702 / 12.349；
gx −0.005 / 0.062 / −0.270 / 0.272；gy −0.000 / 0.095 / −0.369 / 0.275；gz −0.003 / 0.270 / −1.529 / 1.042。

要点：
- 间隔 10 ms 为名义值，但抖动明显（4–15 ms），说明 header 时间戳有抖动，不是严格等间隔（假设：由 USB 传输/驱动缓冲引起）。后续积分若假设固定 dt，需自行决定处理方式。
- header 与 bag 记录时间之差为 0.1–5 ms，两者都单调。
- 静态阶段判定用 1 s 窗口，阈值是我定的（陀螺模长均值 <0.05 rad/s 且加速度模长标准差 <0.1 m/s²），属启发式，非标准方法。

## 图
`results/<bag>/imu_raw_overview.png`：三轴加速度（含模长）、三轴角速度、两个模长子图，灰色为启发式静止窗口。加速度子图里 az 被黑色模长线遮住，单独的 |a| 在第三幅子图。

## 尚未解决
1. 两个 Group14 文件夹哪个是官方数据，需要课程确认。
2. 没有静态标定数据（A1 的结果需另行提供）。
3. 陀螺和加速度单位、轴方向未独立验证。
