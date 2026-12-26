#!/bin/bash
# Build the authors' image groundfusion2:latest from Ground-Fusion++/docker/Dockerfile.
# The Dockerfile expects a folder with Dockerfile, ros.asc, thirdparty/ and src/{Ground-Fusion++,gnss_comm,livox_ros_driver}.
# The wget line of the README saves Google's "too large to scan" page instead of the archive, so the direct address is used.
# The Dockerfile uses package mirrors in China. From our network in Europe the ROS one timed out once, so archive.ubuntu.com
# and packages.ros.org are used here; set MIRRORS=keep to use the authors' mirrors.
# JOBS limits the compiler jobs (install.sh has 32, catkin_make takes all cores).
# BUILD_ARGS: more options for docker build, for example "--network=host".
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
JOBS=${JOBS:-4}
if [ -z "${CTX:-}" ]; then CTX=$(mktemp -d); trap 'rm -rf "$CTX"' EXIT; fi
mkdir -p "$CTX"
ID=1umjPqhYcBjMMFPogh5NlPa7JLTkwftNW
echo "[build] context in $CTX"
curl -fL -C - --retry 10 -o "$CTX/thirdparty.zip" \
  "https://drive.usercontent.google.com/download?id=$ID&export=download&confirm=t"
echo "591fea89d9be8f02211b08e5b31f8d4dcab3164448d5c0531ca572b55b346fcb  $CTX/thirdparty.zip" | sha256sum -c
(cd "$CTX" && unzip -q -o thirdparty.zip && rm thirdparty.zip)
mkdir -p "$CTX/src"
cp -r "$ROOT/Ground-Fusion++" "$ROOT/gnss_comm" "$ROOT/livox_ros_driver" "$CTX/src/"
cp "$ROOT/Ground-Fusion++/docker/ros.asc" "$CTX/"
sed "0,/^FROM.*/s//&\nENV MAKEFLAGS=-j$JOBS\nRUN echo 'Acquire::Retries \"10\";' > \/etc\/apt\/apt.conf.d\/80retries/" \
  "$ROOT/Ground-Fusion++/docker/Dockerfile" > "$CTX/Dockerfile"
if [ "${MIRRORS:-replace}" != keep ]; then
  sed -i -e 's#mirrors.aliyun.com#archive.ubuntu.com#' \
    -e 's#https://mirrors.tuna.tsinghua.edu.cn/ros/ubuntu/#http://packages.ros.org/ros/ubuntu/#' "$CTX/Dockerfile"
fi
sed -i "s/^NR_JOBS=32 /NR_JOBS=$JOBS /" "$CTX/thirdparty/install.sh"
# shellcheck disable=SC2086
docker build --progress=plain ${BUILD_ARGS:-} -t groundfusion2:latest "$CTX"
