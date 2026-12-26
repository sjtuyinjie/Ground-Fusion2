#!/bin/bash
# Fusion plus the mesh node (im_mesh) on the "anomaly" bag, in a virtual display with software OpenGL; saves screenshots.
# Environment: DATA [/data], OUT [a new temporary folder], RATE [0.25] (the software rendering needs most of the CPU time)
set -eo pipefail
DATA=${DATA:-/data}
OUT=${OUT:-$(mktemp -d)}
RATE=${RATE:-0.25}
WS=/root/ws
SRC=$WS/src/Ground-Fusion++
HERE=$(cd "$(dirname "$0")" && pwd)
# shellcheck disable=SC1091
source $WS/devel/setup.bash
mkdir -p "$OUT"
export ROS_HOME=$OUT/ros ROS_LOG_DIR=$OUT/ros/log MESA_GL_VERSION_OVERRIDE=3.3 LIBGL_ALWAYS_SOFTWARE=1 DISPLAY=:49
Xvfb :49 -screen 0 1920x1080x24 -nolisten tcp > "$OUT/xvfb.log" 2>&1 &
XVFB=$!
roscore > "$OUT/roscore.log" 2>&1 &
CORE=$!
trap 'kill $CORE $XVFB 2>/dev/null || true' EXIT
for _ in $(seq 60); do rostopic list > /dev/null 2>&1 && break; sleep 0.5; done
python3 "$HERE/make_config.py" "$SRC/config/realsense/m2dgrp.yaml" "$SRC/lio/launch/run_m2dgrp.launch" "$OUT"
roslaunch "$OUT/run.launch" rviz:=false > "$OUT/nodes.log" 2>&1 &
NODES=$!
roslaunch im_mesh mapping_m2dgrp.launch > "$OUT/mesh.log" 2>&1 &
MESH=$!
sleep 10
rosbag play --quiet -d 2 -r "$RATE" "$DATA/anomaly.bag" --topics /camera/color/image_raw \
  /camera/aligned_depth_to_color/image_raw /camera/imu /odom /rslidar_points > "$OUT/play.log" 2>&1 || true
for shot in 1 2; do sleep 10; import -window root "$OUT/mesh$shot.png"; done
rosnode list | grep -q ImMesh && echo "[mesh] node alive at the end"
for pid in $MESH $NODES; do
  kill -INT "$pid" 2>/dev/null || true
  for _ in $(seq 60); do kill -0 "$pid" 2>/dev/null || break; sleep 0.25; done
  kill -KILL "$pid" 2>/dev/null || true
done
echo "[mesh] screenshots in $OUT"
