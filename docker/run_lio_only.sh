#!/bin/bash
# LIO part alone on a bag with LiDAR and IMU only (M2DGR), with grey images at a chosen rate as time trigger.
# Usage: run_lio_only.sh <bag> <gt txt> <output folder> <image rate Hz> <playback rate> <run> [seconds of the bag]
set -eo pipefail
BAG=$1 GT=$2 OUT=$3 FPS=$4 RATE=$5 RUN=$6 LENGTH=${7:-}
WS=/root/ws
HERE=$(cd "$(dirname "$0")" && pwd)
# shellcheck disable=SC1091
source $WS/devel/setup.bash
DIR=$OUT/fps$FPS/run$RUN
mkdir -p "$DIR"
export ROS_HOME=$OUT/ros ROS_LOG_DIR=$OUT/ros/log MPLCONFIGDIR=$OUT/ros
roscore > "$DIR/roscore.log" 2>&1 &
CORE=$!
trap 'kill $CORE 2>/dev/null || true' EXIT
for _ in $(seq 60); do rostopic list > /dev/null 2>&1 && break; sleep 0.5; done
CONFIG=$WS/src/Ground-Fusion++/lio/config/m2dgr.yaml
rosparam set /config_file "$CONFIG"
$WS/devel/lib/groundfusion2/groundfusion2_eskf --config_yaml "$CONFIG" > "$DIR/lio.log" 2>&1 &
LIO=$!
python3 "$HERE/blank_camera.py" "$FPS" /handsfree/imu > "$DIR/camera.log" 2>&1 &
CAM=$!
rosbag record -q -O "$DIR/out.bag" /laser_pose /orin_laser_pose /text __name:=rec > "$DIR/record.log" 2>&1 &
REC=$!
sleep 5
# shellcheck disable=SC2086
rosbag play --quiet -d 2 -r "$RATE" ${LENGTH:+-u $LENGTH} "$BAG" > "$DIR/play.log" 2>&1 || true
sleep 5
kill -0 $LIO 2>/dev/null && echo "[lio] fps $FPS run $RUN: node alive at the end"
rosnode kill /rec > /dev/null 2>&1 || true
for _ in $(seq 40); do [ -f "$DIR/out.bag" ] && break; sleep 0.25; done
for pid in $REC $CAM $LIO; do
  kill -INT "$pid" 2>/dev/null || true
  for _ in $(seq 40); do kill -0 "$pid" 2>/dev/null || break; sleep 0.25; done
  kill -KILL "$pid" 2>/dev/null || true
done
cat "$DIR/camera.log"
python3 "$HERE/evaluate.py" "$GT" "$DIR/out.bag" "lio_only_fps$FPS" "$RUN" "$DIR/traj" | tee -a "$OUT/results.txt"
