#!/usr/bin/env bash
# Load the existing PC overlay and run only the LightNav node.
script_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)" || exit 1
ros_workspace="${LITE3_ROS_WS:-$HOME/ros2_ws}"
source "$ros_workspace/scripts/pc_ros_env.bash" || exit 1
exec /usr/bin/python3 -B "$script_dir/lite3_live.py" "$@"
