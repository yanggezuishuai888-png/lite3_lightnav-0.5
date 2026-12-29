#!/usr/bin/env bash
# Save the sensor stream and per-request timing from a LightNav run.
set -e

if (( $# > 1 )); then
  echo '用法：record_latency.sh [输出目录]' >&2
  exit 2
fi

ros_workspace="${LITE3_ROS_WS:-$HOME/ros2_ws}"
source "$ros_workspace/scripts/pc_ros_env.bash"

bag_dir="${1:-$HOME/bag/lightnav_latency_$(date +%Y%m%d-%H%M%S)}"
mkdir -p -- "$(dirname -- "$bag_dir")"
qos_file=$(mktemp)
trap 'rm -f -- "$qos_file"' EXIT
cat > "$qos_file" <<'YAML'
/lite3/camera/infra1/image_rect_raw:
  reliability: best_effort
  durability: volatile
  history: keep_last
  depth: 10
/tf_static:
  reliability: reliable
  durability: transient_local
  history: keep_last
  depth: 10
YAML

printf 'MCAP 输出目录 %s\n' "$bag_dir"
ros2 bag record --storage mcap --output "$bag_dir" \
  --node-name lightnav_latency_recorder --disable-keyboard-controls \
  --qos-profile-overrides-path "$qos_file" \
  --topics /lite3/camera/infra1/image_rect_raw \
  /lite3/leg_odom2 /odometry/filtered /tf /tf_static \
  /lite3/gateway/status /lite3/gateway/link_valid /lite3/gateway/source_time_valid \
  /lightnav/timing /lightnav/status /lightnav/path /lightnav/path_local \
  /cmd_vel /lightnav/cmd_vel_preview /lightnav/cmd_vel_teleop
