#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
paths=(uav_camera_adapter)
if [[ ${1:-} == --hik ]]; then
  paths+=(../hikrobot_camera)
elif [[ $# != 0 ]]; then
  echo "Usage: $0 [--hik]" >&2; exit 2
fi
colcon build --base-paths "${paths[@]}" --build-base "$HOME/.cache/gazebo_sim_autonomy/build_lio" --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
if [[ ${1:-} == --hik ]]; then
  test -x install/hikrobot_camera/lib/hikrobot_camera/camera_node || { echo 'Check MVS SDK installation' >&2; exit 1; }
fi
