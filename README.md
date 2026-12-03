# RPCN_A2_PDR — Pedestrian Dead Reckoning：Person 1（数据提取 + A1 标定校正）

课程：University of Twente，Robotic Perception，Assignment A2（课程仓库 https://github.com/vlehtola/slam-course ，`RPCN_PART_A2/Assignment.md`）。
本仓库只包含 Person 1 的工作：数据下载、IMU 提取（Docker + ROS）、质量检查、提取一致性验证、A1 标定校正。**没有做** PDR、积分、步态检测、轨迹推算。

## 交付给 Person 2 的核心文件
| 文件 | 内容 |
|---|---|
| `data/processed/imu_raw.csv` | 原始 /imu/data 六轴（未做任何修正） |
| `data/processed/imu_calibrated.csv` | 按 A1 推荐参数校正后的六轴，其余列与原始文件逐字节相同 |
| `config/calibration.json` | 标定参数、单位、来源、数学定义、限制 |
| `README.md` | 本文件 |
另有 `data/processed/imu_raw_docker.csv`（Docker/ROS 提取，与 `imu_raw.csv` 文本逐字节相同，标定脚本的实际输入）。

## 数据
- 来源：课程提供的 SURFdrive 分享链接（链接访问码不在此记录）。组别 Group14（共享里有 `Group 14` 与 `2026ppdgroup14` 两个文件夹，哪个是官方数据尚待课程确认）。
- 主 bag：`Group 14/_202611301638.46.bag`（2113841343 B，163.7 s，ROS1 bag v2.0），动态行走数据。共享中没有静态标定 bag；A1 的静态标定来自 A1 报告。
- 原始 bag 不在仓库中（单个 2 GB 以上，超过 GitHub 限制）；校验和见 `docs/SHA256SUMS_raw.txt`，下载脚本 `scripts/download_group14.sh`。
- 其他 3 个 bag（`2026ppdgroup14/…`）也已用 rosbags 提取在 `data/processed/<bag>/`，不是主数据。

## 提取：已使用 Docker + ROS 完成
- 课程镜像 `rpcna`（`docker build . -t rpcna`，Dockerfile 来自课程仓库 commit `c06fcec`）：ROS Noetic、rosbag 1.17.4。
- 在容器内用 ROS `rosbag` Python 接口直接读 bag（不播放，不丢第一/最后一帧），并用课程工具 `rostopic echo -b <bag> -p /imu/data` 对照。命令：`bash scripts/run_docker_extract.sh`。
- 之前用 Python `rosbags` 库提取了一次（`scripts/extract_imu.py`）。**三者验证完全一致**（`scripts/compare_extractions.py`，`results/docker_vs_rosbags/compare.json`）：
  - 行数 16367 = 16367 = 16367；第一帧 header stamp 1796053129836304243 ns、最后一帧 1796053293493180140 ns 相同；
  - 逐行 header stamp、bag 记录时间、seq、frame_id 全部相同，顺序一致；
  - 六轴数值位级相同（最大绝对差 0.0）；无 NaN、无重复时间戳；`imu_raw.csv` 与 `imu_raw_docker.csv` 文本逐字节相同。
- 详见 `docs/DOCKER_EXTRACTION.md`。

## CSV 字段
`imu_raw.csv`、`imu_raw_docker.csv`、`imu_calibrated.csv` 列相同：
| 列 | 含义 | 单位 |
|---|---|---|
| `bag_time_ns` | bag 记录时间（rosbag 记录该消息的主机时间） | ns（整数，Unix epoch） |
| `header_stamp_ns` | 消息 `header.stamp`（驱动给的采样时间戳） | ns（整数，Unix epoch） |
| `rel_time_s` | `header_stamp_ns` 减第一条的 header stamp | s |
| `seq` | 消息 header.seq（连续） | — |
| `frame_id` | `imu_link` | — |
| `ax, ay, az` | `linear_acceleration` x/y/z | m/s²（ROS 约定；实测 \|a\|≈9.85，与 m/s² 吻合） |
| `gx, gy, gz` | `angular_velocity` x/y/z | rad/s（ROS 约定；**未独立验证**） |
`imu_calibrated.csv` 只有这六列的数值不同。

## 时间戳（Person 2 积分时务必读）
- IMU 标称频率 100 Hz（实测平均 100.002 Hz）。
- 三种时间：
  1. **header timestamp**（`header_stamp_ns`）：驱动写入的采样时间，是原始采样时间的最佳可用代表。
  2. **bag recording timestamp**（`bag_time_ns`）：rosbag 记录时的主机时间，比 header 晚 0.35–4.9 ms（均值 0.65 ms，不恒定）。不要把它当采样时间。
  3. **device time reference**（`/imu/time_ref` 的 `time_ref`，未放进主 CSV；在 `data/processed/Group_14__202611301638.46/imu_time_ref.csv`）：相邻间隔每一个都正好是 10000 µs（16365 个间隔），比 `/imu/data` 少 1 条。**它是传感器真实时钟还是驱动按序号生成的计数，目前无法确认**（驱动在镜像里只有二进制）。
- 抖动检查结果（`results/docker_vs_rosbags/jitter.json`）：header 间隔均值 9999.8 µs、标准差 488.8 µs、范围 4276–15263 µs；bag 间隔标准差 578.5 µs、范围 4257–15506 µs；seq 连续，没有丢样本。抖动存在于 header 时间戳本身，记录过程又额外增加了一些。抖动的具体来源**无法由现有数据确定**。
- 积分建议：可用 header timestamp 逐样本计算实际 dt（`np.diff(header_stamp_ns)*1e-9`）；也可用名义 dt=0.01 s。两种选择的差别没有评估，由 Person 2 决定并记录。device time reference 的来源确认之前，不要依赖它。

## A1 标定
- 来源：`IMU_Calibration_Report_A1_Group14.pdf`，第 1 页 Table 1，`Recommended (mean)` 行；设备 Xsens MTi-300；A1 使用的当地重力 9.81255 m/s²。参数由用户提供，**我们没有重新估计或修改**，也没有 PDF 原文可核对（仅核对了 mm/s²→m/s²、mrad/s→rad/s、ppm→1e-6 的换算）。
- 参数（x, y, z）：

| | 加速度计 | 陀螺仪 |
|---|---|---|
| bias | [−0.0253, 0.0546, 0.0125] m/s² | [−0.00503, −0.00037, −0.00287] rad/s |
| scale factor error | [156, −582, 58] ppm = [1.56e-4, −5.82e-4, 5.8e-5] | [0, 0, 0] |

- 模型与校正：`measurement = (1 + scale) × true + bias + noise`；逐轴 `calibrated = (raw − bias) / (1 + scale)`（float64）。陀螺 scale 为 0，因此只做 bias 校正。陀螺 scale=0 是因为静态实验无法可靠估计，**不代表真实比例因子误差为零**。加速度计 Z 的 58 ppm 不确定性大，但按 A1 推荐使用。没有使用 placement 敏感性分析的替代参数 [318, −439, 112] ppm。
- 命令：`python scripts/calibrate_imu.py`（读 `config/calibration.json`，输入 `imu_raw_docker.csv`，输出 `imu_calibrated.csv`）；`python scripts/validate_calibration.py`（验证）。
- 没有做滤波、插值、重采样、重力补偿、姿态/速度/位置积分。

### 标定验证（`results/calibration/validation.json`）
- 行数：raw 16367、docker 16367、calibrated 16367；表头、时间戳（header 与 bag）、seq、frame_id、rel_time_s 与原始文件逐字节相同；校正后无 NaN/Inf。
- 逆运算 `cal×(1+s)+b` 与 raw 的最大绝对误差 1.8e-15（float64 舍入）；随机 5 行逐元素手算一致。
- 六轴统计（动态全程，16367 个样本）：

| 轴 | raw 均值 | cal 均值 | raw 标准差 | cal 标准差 | raw 最小/最大 | cal 最小/最大 | 校正量均值 | 校正量范围 |
|---|---|---|---|---|---|---|---|---|
| ax | −0.07120 | −0.04590 | 0.58901 | 0.58892 | −3.17471 / 2.01513 | −3.14892 / 2.04012 | +0.02531 | 0.02498 … 0.02579 |
| ay | −0.21525 | −0.27000 | 0.55609 | 0.55641 | −2.60027 / 2.46977 | −2.65642 / 2.41658 | −0.05476 | −0.05615 … −0.05319 |
| az | 9.81730 | 9.80423 | 0.52261 | 0.52258 | 7.70162 / 12.34859 | 7.68867 / 12.33537 | −0.01307 | −0.01322 … −0.01295 |
| gx | −0.00499 | 0.00004 | 0.06197 | 0.06197 | −0.27005 / 0.27180 | −0.26502 / 0.27683 | +0.00503 | 恒定 |
| gy | −0.00022 | 0.00015 | 0.09510 | 0.09510 | −0.36939 / 0.27517 | −0.36902 / 0.27554 | +0.00037 | 恒定 |
| gz | −0.00289 | −0.00002 | 0.26998 | 0.26998 | −1.52928 / 1.04245 | −1.52641 / 1.04532 | +0.00287 | 恒定 |
（加速度 m/s²，角速度 rad/s。）校正量相对运动幅度很小；动态数据整体均值变化**不能**用来判断标定是否有效，这里不作此用途。
- 图：`results/calibration/calibration_compare.png`（六轴前后对比）、`correction_applied.png`（校正量随时间）。
- 静止段参考（仅供参考，不是有效性证明）：记录末尾一段 5.66 s 静止（启发式判定，见 `scripts/qc_imu.py`）。加速度模长 raw 9.8248 → cal 9.8142 m/s²，与 A1 重力 9.81255 的差 +0.0122 → +0.0017；陀螺均值 raw [−0.0098, −0.0005, −0.0043] → cal [−0.0048, −0.0002, −0.0014] rad/s。只有一段短静止，姿态和温度状态未知，**没有为了让数值符合 g 或 0 而改动任何测量值**。

## 尚未确认的问题与局限
1. **是否同一台 IMU 未确认**：A1 报告说设备是 Xsens MTi-300，但本 bag 里没有 IMU 序列号或型号（`/diagnostics` 只有 Hokuyo 激光，rosout 无 IMU 信息；Docker 里装的是 Xsens MTi 驱动）。无法确认动态数据和 A1 静态数据来自同一台设备。
2. **坐标轴和单位未对照确认**：动态数据的轴向（frame `imu_link`）与 A1 静态实验的 X/Y/Z 定义是否一致，没有证据；加速度单位有实测支持（|a|≈9.85），陀螺单位只是 ROS 约定。
3. 标定参数是用户转录的，未对照 PDF 原文；加速度计 Z scale 估计不确定性大。
4. device time reference 的来源（真实设备时钟还是驱动计数）未确认；header 抖动来源未确定。
5. Group14 共享里两个文件夹哪个是官方数据未确认；主数据选的是 `Group 14` 文件夹里唯一含 IMU 的 bag。
6. 静止段检查仅 1 段、5.66 s，不能验证标定。

## 目录
```
config/calibration.json     标定参数与定义
data/raw/                   原始 bag（不进 git）
data/processed/             imu_raw.csv, imu_raw_docker.csv, imu_calibrated.csv, imu_rostopic_echo_p.csv, 各 bag 子目录
scripts/                    inspect_remote_bag.py, download_group14.sh, extract_imu.py（rosbags）, qc_imu.py,
                            docker_extract_imu.py + run_docker_extract.sh（Docker/ROS）, compare_extractions.py,
                            calibrate_imu.py, validate_calibration.py
results/                    <bag>/qc.json+图；docker_vs_rosbags/；calibration/
docs/                       DATA_NOTES.md, DOCKER_EXTRACTION.md, docker_*.txt/log, course_*（课程 Docker 文件副本）
```

## 环境与复现
- Python 3.14 venv（rosbags 0.11.11、numpy、pandas、matplotlib；`python3 -m venv .venv && .venv/bin/pip install rosbags numpy pandas matplotlib`）；Docker 29.1.3，镜像 `rpcna`。
- 复现顺序：下载 → `bash scripts/run_docker_extract.sh` → `python scripts/compare_extractions.py` → `python scripts/calibrate_imu.py` → `python scripts/validate_calibration.py`。脚本在项目根目录运行。
