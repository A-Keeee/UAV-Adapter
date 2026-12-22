#!/usr/bin/env bash
# Ubuntu 22.04 / ROS 2 Humble. No global or privileged installation.
set -euo pipefail
gentl=false
rgbd=false
for option in "$@"; do
    case "$option" in
        --gentl) gentl=true ;;
        --rgbd) rgbd=true ;;
        *) echo "Usage: $0 [--gentl] [--rgbd]" >&2; exit 2 ;;
    esac
done
/usr/bin/python3 -c 'import cv2, gi, numpy, yaml'
prefix="$HOME/.local/opt/uav_camera"
stage=$(mktemp -d)
trap 'rm -rf -- "$stage"' EXIT
cd "$stage"
apt-get download libaravis-0.8-0 gir1.2-aravis-0.8 aravis-tools-cli v4l-utils libv4l2rds0 libv4l-0 libv4lconvert0
mkdir -p "$prefix"
for pkg in ./*.deb; do
    dpkg-deb -x "$pkg" "$prefix"
done
if "$gentl"; then
    /usr/bin/python3 -m pip install --target "$prefix/python" --upgrade --no-deps harvesters==1.4.3 genicam==1.6.0
fi
lib="$prefix/usr/lib/$(/usr/bin/python3 -c 'import sysconfig;print(sysconfig.get_config_var("MULTIARCH"))')"
export LD_LIBRARY_PATH="$lib:${LD_LIBRARY_PATH:-}" GI_TYPELIB_PATH="$lib/girepository-1.0:${GI_TYPELIB_PATH:-}"
"$prefix/usr/bin/v4l2-ctl" --version
/usr/bin/python3 -c 'import gi;gi.require_version("Aravis","0.8");from gi.repository import Aravis;print("Aravis ready")'
if "$gentl"; then
    PYTHONPATH="$prefix/python:${PYTHONPATH:-}" /usr/bin/python3 -c 'from harvesters.core import Harvester;print("GenTL ready")'
fi
if "$rgbd"; then
    mkdir rgbd
    cd rgbd
    apt-get download ros-humble-{librealsense2,realsense2-camera,realsense2-camera-msgs,orbbec-camera,orbbec-camera-msgs,diagnostic-updater,image-publisher,backward-ros} python3-tabulate
    for pkg in ./*.deb; do
        dpkg-deb -x "$pkg" "$prefix/rgbd"
    done
    echo "RGBD drivers installed for camera_profile. Check USB permissions with the actual devices."
fi
