# Docker + ROS 提取与一致性验证（Person 1）

## Docker 环境
- 当前用户在 `docker` 组，无需 sudo；Docker 29.1.3。
- 课程镜像 `rpcna` 服务器上原来没有，按课程流程 `docker build . -t rpcna`（目录 `slam-course/RPCN_PART_A2`，课程仓库 commit `c06fcec`）构建成功（日志 `docs/docker_build.log`）。构建只增加了一个镜像，没有改动系统环境，没有用 sudo。
- 镜像内：ROS Noetic，`ros-noetic-rosbag 1.17.4`，`ros-noetic-xsens-mti-driver 0.2021.4`，Python 3.8.10（`docs/docker_env.txt`）。
- 课程的 Dockerfile、run_docker.sh 副本：`docs/course_Dockerfile.txt`、`docs/course_run_docker.sh.txt`。
- 与课程 `run_docker.sh` 的差异（假设这些对离线读 bag 没有影响）：不加 `--privileged`、X11、`--net=host`（离线读取不需要）；以当前用户身份运行；bag 以只读挂载；不启动 roscore。

## 为什么不用 `rosbag play` + `rostopic echo`
课程流程是边播放边订阅，订阅启动晚于播放会丢第一批消息，输出的是接收时刻。这里改为直接读 bag 文件：
1. 主提取：`rosbag.Bag.read_messages(topics=['/imu/data'])`（`scripts/docker_extract_imu.py`，容器内运行）。
2. 对照提取：课程工具 `rostopic echo -b <bag> -p /imu/data`（`-b` 直接读 bag，不播放）。
两种方式都没有播放，因此不存在订阅顺序丢帧，也不会把系统时间当采样时间。`header.stamp` 与 bag 记录时间 `t` 分别保存。

## 命令（一键：`bash scripts/run_docker_extract.sh`）
```
docker build . -t rpcna          # 在 slam-course/RPCN_PART_A2
docker run --rm --user $(id -u):$(id -g) -e HOME=/tmp -v <bag目录>:/bags:ro -v scripts:/scripts:ro -v data/processed:/out rpcna \
  bash -c "source /opt/ros/noetic/setup.bash; python3 /scripts/docker_extract_imu.py /bags/_202611301638.46.bag /out/imu_raw_docker.csv"
docker run ... rpcna bash -c "source /opt/ros/noetic/setup.bash; rostopic echo -b /bags/_202611301638.46.bag -p /imu/data" > data/processed/imu_rostopic_echo_p.csv
python scripts/compare_extractions.py      # 逐行对比 + 抖动分析
```
使用的 bag 与之前完全相同：`Group 14/_202611301638.46.bag`（未重新下载、未更换）。`docs/docker_rosbag_info.txt` 是 ROS 的 `rosbag info`：/imu/data 16367 条，全 bag 149264 条。重跑一次提取，输出与上次逐字节相同。

## 输出文件
- `data/processed/imu_raw_docker.csv`（Docker/ROS 提取，格式同 `imu_raw.csv`，未覆盖后者）
- `data/processed/imu_rostopic_echo_p.csv`（`rostopic echo -b -p` 原样输出，含 orientation 与协方差列）
- `results/docker_vs_rosbags/compare.json`、`jitter.json`、`jitter_header_vs_bag.png`

## 一致性结果（`compare.json`）
| 检查项 | rosbags (`imu_raw.csv`) vs Docker rosbag API | vs `rostopic echo -b -p` |
|---|---|---|
| 行数 | 16367 = 16367 | 16367 = 16367 |
| 第一帧 header stamp | 1796053129836304243 ns，相同 | 相同 |
| 最后一帧 header stamp | 1796053293493180140 ns，相同 | 相同 |
| 第一/最后 bag 记录时间 | 1796053129836893399 / 1796053293493897479 ns，相同 | 相同 |
| 逐行 header stamp、bag time、seq、frame_id | 全部相同 | 全部相同 |
| 六轴数值 | 位级相同（最大绝对差 0.0） | 位级相同（最大绝对差 0.0） |
| 顺序 | header 严格递增，seq 连续（170…），顺序一致 | 一致 |
| NaN / 重复 header stamp / 重复 bag time | 0 / 0 / 0 | — |
| 文本文件 | `imu_raw.csv` 与 `imu_raw_docker.csv` 文本逐字节相同 | — |
结论：三种读取方式**完全一致**，没有浮点精度、输出格式、时间戳定义或丢帧导致的差异（因为没有差异，不需要进一步归因）。注意：两个 CSV 同样是我写的格式，一致性说明的是"读取结果一致"，不是"与课程老师的 txt 格式一致"。

## 采样时间抖动（`jitter.json`，主 bag 16367 条）
| 量 | 均值 | 标准差 | 最小 | 最大 |
|---|---|---|---|---|
| 相邻间隔 header stamp (µs) | 9999.8 | 488.8 | 4276 | 15263 |
| 相邻间隔 bag 记录时间 (µs) | 9999.8 | 578.5 | 4257 | 15506 |
| bag 时间 − header stamp (µs) | 648 | 196 | 351 | 4937 |
| 设备 `/imu/time_ref` 间隔 (µs) | 10000 | 0 | 10000 | 10000 |

- header 间隔落在 9–11 ms 之外的占 1.9%；bag 间隔占 6.1%。
- header 间隔与 bag 间隔相关系数 0.877；二者之差的标准差 278 µs。
- header 间隔偏差的 1 阶自相关为 −0.33（间隔长之后倾向于变短）。
- `/imu/time_ref` 在 16365 个相邻间隔中**每一个都恰为 10000 µs**；`/imu/data` 的 seq 连续，没有丢样本。`/imu/time_ref` 比 `/imu/data` 少 1 条（16366 vs 16367），对不上的是 header 时间戳匹配不到的那 1 条。
- 对齐后，header stamp 相对 time_ref 的线性漂移约 −2.8 ms/163 s（约 17 ppm），去掉线性项后的残差标准差 458 µs。

可以确定的：
1. 抖动存在于 header 时间戳本身（不是读取方式造成的，三种读取一致）。
2. 记录过程额外增加了抖动：bag 间隔的标准差比 header 大（578 vs 489 µs），bag 时间滞后 header 0.35–4.9 ms 且不恒定。
3. 样本没有丢失，传感器的采样计数是严格 10 ms。

不能确定的：
- `/imu/time_ref` 是否是真正的设备采样时钟，还是驱动按样本序号生成的计数（如果是后者，它必然很规则，就不能说明传感器时钟本身稳定）。Xsens 驱动在镜像里只有二进制，我没有源码可以确认 header 时间戳在哪一步、用什么时间盖的。
- 因此 header 抖动的具体来源（主机接收时刻打戳、USB/串口缓冲、驱动处理）**无法由现有数据确定**。数据只与"时间戳在规则采样上叠加了抖动"这一说法相符（负自相关、设备计数规则），这是一致性证据，不是定论。
图：`results/docker_vs_rosbags/jitter_header_vs_bag.png`。

## 单位核实
- ROS `sensor_msgs/Imu` 消息定义注释（从镜像里 xsens 驱动二进制内嵌的消息定义读到）："Accelerations should be in m/s^2 (not in g's), and rotational velocity should be in rad/sec"。
- 实测：主 bag 加速度模长均值 9.854 m/s²（若单位是 g 应约 1），与 m/s² 一致。
- 陀螺仪：没有独立验证。镜像里的驱动是二进制，里面没有单位字符串；要靠已知转角验证就必须积分，本阶段按要求不做。陀螺单位目前只能说"按 ROS 消息约定为 rad/s"（未实测）。
- 所有 CSV 都是原始测量值，没有滤波、重采样、插值、标定、重力补偿或积分。

## 补充（2026-12-03，读驱动源码后）
读了 Xsens 驱动源码（tag 0.2021.4，详见 `results/unit_validation/unit_validation_report.md`）后，上面"不能确定的"两点有了源码证据（前提：镜像里的二进制由该 tag 编译，这是假设，未验证）：
- `header.stamp` 是驱动回调里取的主机时间 `ros::Time::now()`（`src/xdacallback.cpp:68`），**不是设备采样时间**。因此 header 间隔的抖动来自主机接收时刻（USB/XDA 线程调度），不是传感器采样不均匀。
- `/imu/time_ref` 的 `time_ref` 来自设备的 `sampleTimeFine`（`timereferencepublisher.h:59`，10 kHz 计数），是设备时钟，不是驱动按序号生成的；它每个间隔恰为 10 ms，说明设备按 100 Hz 均匀采样。
- 对积分的含义：名义 dt=0.01 s 比 header 逐样本 dt 更接近真实采样间隔（header 间隔包含主机抖动）。两种选择的影响没有在本阶段评估。
