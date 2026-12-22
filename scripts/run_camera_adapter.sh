#!/usr/bin/env bash
# One local process per camera. Use Ctrl+C to stop the managed driver.
set -eo pipefail
cd "$(dirname "$0")/.."
source /opt/ros/humble/setup.bash
source install/setup.bash
if [[ ${1:-} == --list ]]; then
    exec ros2 run uav_camera_adapter camera_profile "$@"
fi
profile="${UAV_CAMERA_CONFIG:-$HOME/uav_config/camera.yaml}"
if [[ ! -e "$profile" && -z ${UAV_CAMERA_CONFIG:-} ]]; then
    mkdir -p "$HOME/uav_config"
    cp -n uav_camera_adapter/config/camera.yaml "$profile"
fi
exec ros2 run uav_camera_adapter camera_profile "$profile" --run "$@"
