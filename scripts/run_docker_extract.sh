#!/usr/bin/env bash
# Extract /imu/data from the main bag inside the course image `rpcna` (built from slam-course/RPCN_PART_A2/Dockerfile).
# Deviations from the course run_docker.sh: no --privileged / X11 / --net=host (not needed for offline bag reading);
# runs as the calling user; bag mounted read-only; no roscore needed because nothing is played back.
set -eu
HERE="$(cd "$(dirname "$0")/.." && pwd)"
BAG_DIR="$(readlink -f "$HERE/data/raw/Group_14")"
BAG=_202611301638.46.bag
OUT="$HERE/data/processed"
mkdir -p "$OUT" "$HERE/docs"
RUN="docker run --rm --user $(id -u):$(id -g) -e HOME=/tmp -v $BAG_DIR:/bags:ro -v $HERE/scripts:/scripts:ro -v $OUT:/out rpcna"
# 1) image / ROS info
$RUN bash -c 'source /opt/ros/noetic/setup.bash; echo ROS_DISTRO=$ROS_DISTRO; dpkg -l ros-noetic-rosbag ros-noetic-xsens-mti-driver | tail -2; python3 --version' | tee "$HERE/docs/docker_env.txt"
# 2) bag info as seen by ROS tools
$RUN bash -c "source /opt/ros/noetic/setup.bash; rosbag info /bags/$BAG" > "$HERE/docs/docker_rosbag_info.txt"
# 3) main extraction (rosbag API, no playback)
$RUN bash -c "source /opt/ros/noetic/setup.bash; python3 /scripts/docker_extract_imu.py /bags/$BAG /out/imu_raw_docker.csv"
# 4) cross-check with the course tool: rostopic echo reading from the bag file (-b), plain CSV (-p); also no playback
$RUN bash -c "source /opt/ros/noetic/setup.bash; rostopic echo -b /bags/$BAG -p /imu/data" > "$OUT/imu_rostopic_echo_p.csv"
wc -l "$OUT/imu_raw_docker.csv" "$OUT/imu_rostopic_echo_p.csv"
