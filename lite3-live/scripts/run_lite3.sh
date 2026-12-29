#!/usr/bin/env bash
# Load the existing PC overlay and run only the LightNav node.
# Resolve the shortcut in lite3-live/ without changing the caller's directory.
script_path="$(realpath -- "${BASH_SOURCE[0]}")" || exit 1
live_dir="$(dirname -- "$(dirname -- "$script_path")")" || exit 1
ros_workspace="${LITE3_ROS_WS:-$HOME/ros2_ws}"
source "$ros_workspace/scripts/pc_ros_env.bash" || exit 1
exec /usr/bin/python3 -B "$live_dir/lite3_lightnav/lite3_live.py" "$@"
