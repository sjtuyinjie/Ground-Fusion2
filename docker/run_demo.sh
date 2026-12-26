#!/bin/bash
# Play the M2DGR-plus "anomaly" bag through the released run_m2dgrp.launch (LIO + VIO + fusion) and compute the ATE.
#
# Environment (defaults in brackets):
#   DATA   folder with anomaly.bag and anomaly_gt.txt [/data]
#   OUT    result folder [a new temporary folder]
#   RUNS   runs per case [3]
#   RATE   playback rate [0.5]
#   CASES  "name|LiDAR disturbance|VIO config overrides" ["released|| noise0.5|noise,0.5,14,24| sector10|sector,10,14,24|"]
#          disturbance: mode,value,start,end (see degrade.py); overrides: key=value,key=value
#   STRICT 1: the exit code covers both criteria, not only C1 (see verdict.py) [0]
#   SEQ    file name of the bag [anomaly]    LAUNCH, VIO  released launch file and VIO config [run_m2dgrp.launch, m2dgrp.yaml]
set -eo pipefail
DATA=${DATA:-/data}
OUT=${OUT:-$(mktemp -d)}
RUNS=${RUNS:-3}
RATE=${RATE:-0.5}
CASES=${CASES:-released|| noise0.5|noise,0.5,14,24| sector10|sector,10,14,24|}
SEQ=${SEQ:-anomaly}
LAUNCH=${LAUNCH:-run_m2dgrp.launch}
VIO=${VIO:-m2dgrp.yaml}
WS=/root/ws
SRC=$WS/src/Ground-Fusion++
HERE=$(cd "$(dirname "$0")" && pwd)
# shellcheck disable=SC1091
source $WS/devel/setup.bash
mkdir -p "$OUT"
RESULTS=$OUT/results.txt
touch "$RESULTS"
export ROS_HOME=$OUT/ros ROS_LOG_DIR=$OUT/ros/log MPLCONFIGDIR=$OUT/ros
echo "[demo] results in $OUT, rate $RATE, $RUNS runs per case"

roscore > "$OUT/roscore.log" 2>&1 &
CORE=$!
trap 'kill $CORE 2>/dev/null || true' EXIT
for _ in $(seq 60); do rostopic list > /dev/null 2>&1 && break; sleep 0.5; done
rostopic list > /dev/null || { echo "[demo] roscore did not start, see $OUT/roscore.log"; exit 1; }

stop() { # pid: SIGINT, then SIGKILL after 15 s
  kill -INT "$1" 2>/dev/null || true
  for _ in $(seq 60); do kill -0 "$1" 2>/dev/null || break; sleep 0.25; done
  kill -KILL "$1" 2>/dev/null || true
  { wait "$1" || true; } 2>/dev/null
}

run_one() { # name disturbance overrides run
  local dir=$OUT/$1/run$4 nodes rec relay= cloud=/rslidar_points
  mkdir -p "$dir"
  # shellcheck disable=SC2086
  python3 "$HERE/make_config.py" "$SRC/config/realsense/$VIO" "$SRC/lio/launch/$LAUNCH" "$dir" ${3//,/ }
  roslaunch "$dir/run.launch" rviz:=false > "$dir/nodes.log" 2>&1 &
  nodes=$!
  if [ -n "$2" ]; then
    # shellcheck disable=SC2086
    python3 "$HERE/degrade.py" ${2//,/ } > "$dir/degrade.log" 2>&1 &
    relay=$!
    cloud=/rslidar_raw
  fi
  rosbag record -q -O "$dir/out.bag" /laser_pose /orin_laser_pose /text /odom __name:=rec > "$dir/record.log" 2>&1 &
  rec=$!
  sleep 6
  rosbag play --quiet -d 2 -r "$RATE" "$DATA/$SEQ.bag" /rslidar_points:=$cloud --topics /camera/color/image_raw \
    /camera/aligned_depth_to_color/image_raw /camera/imu /odom /rslidar_points > "$dir/play.log" 2>&1 || true
  sleep 5
  local alive
  alive=$(rosnode list 2>/dev/null | grep -cE '^/(groundfusion2_eskf|main|vins_node|vins_estimator)$' || true)
  rosnode kill /rec > /dev/null 2>&1 || true
  for _ in $(seq 40); do [ -f "$dir/out.bag" ] && break; sleep 0.25; done
  stop $rec
  [ -n "$relay" ] && stop $relay
  stop $nodes
  python3 "$HERE/evaluate.py" "$DATA/${SEQ}_gt.txt" "$dir/out.bag" "$1" "$4" "$dir/traj" | tee -a "$RESULTS"
  echo "[node] $1 run$4 nodes alive at the end: $alive | $(cat "$dir/degrade.log" 2>/dev/null || true)" | tee -a "$RESULTS"
}

for case in $CASES; do
  IFS='|' read -r name disturb overrides <<< "$case"
  for run in $(seq "$RUNS"); do run_one "$name" "$disturb" "$overrides" "$run"; done
done
python3 "$HERE/verdict.py" "$RESULTS"
