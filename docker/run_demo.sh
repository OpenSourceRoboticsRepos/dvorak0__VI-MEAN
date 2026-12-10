#!/bin/bash
# Headless VI-MEAN demo: monocular VIO + CUDA motion stereo + OpenChisel TSDF on EuRoC V1_02_medium.
# Usage (inside the container): run_demo.sh [bag] [duration_s] [rate] [start_s]
set -e
source /catkin_ws/devel/setup.bash
BAG=${1:-/data/V1_02_medium.bag}
DUR=${2:-40}
RATE=${3:-0.5}
START=${4:-10}
export ROS_MASTER_URI=${ROS_MASTER_URI:-http://localhost:11399}
PORT=${ROS_MASTER_URI##*:}
mkdir -p /out /home/yzf /home/dvorak
if [ ! -s "$BAG" ]; then
  echo "[demo] $BAG not found; fetching EuRoC V1_02_medium (~1.25 GB)"
  /opt/vimean_docker/fetch_euroc.sh "$(dirname "$BAG")"
fi
nvidia-smi --query-gpu=name,driver_version --format=csv,noheader || echo "[demo] WARNING: no GPU visible"
roscore -p "$PORT" > /out/roscore.log 2>&1 &
sleep 4
roslaunch -p "$PORT" /opt/vimean_docker/euroc_mono.launch bag:="$BAG" duration:="$DUR" rate:="$RATE" start:="$START" > /out/launch.log 2>&1 &
LPID=$!
TIMEOUT=$(python3 -c "print(int($DUR/$RATE + 120))")
set +e
python3 /opt/vimean_docker/monitor.py "$TIMEOUT" /out/vi_mean_mesh.ply
RC=$?
grep -E "PW CUDA Time part 2|update costs" -h ~/.ros/log/latest/stereo_mapper*.log 2>/dev/null | tail -3
kill -INT $LPID 2>/dev/null; sleep 3; pkill -f roscore
rm -rf /out/roslog; cp -rL ~/.ros/log/latest /out/roslog 2>/dev/null || true
exit $RC
