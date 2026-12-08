#!/usr/bin/env bash
# Load the local ROS overlay before opening the manual acceptance queue.
set -euo pipefail
repo_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)
set +u
source /opt/ros/humble/setup.bash
source "$repo_dir/install/setup.bash"
set -u
exec /usr/bin/python3 "$repo_dir/scripts/manual_acceptance.py" "$@"
