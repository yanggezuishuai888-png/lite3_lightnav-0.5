#!/usr/bin/env bash
# Local regression tests only. Never load the robot overlay or use an API key.
set -eo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
unset LIGHT_API_KEY

case "${1:-}" in
  --geometry)
    exec python3 -B -m unittest discover -s tests -t . -p test_geometry.py ;;
  "")
    source /opt/ros/jazzy/setup.bash
    unset CYCLONEDDS_URI ROS_DISCOVERY_SERVER ROS_LOCALHOST_ONLY RMW_IMPLEMENTATION
    export ROS_DOMAIN_ID=149 ROS_AUTOMATIC_DISCOVERY_RANGE=OFF
    exec /usr/bin/python3 -B -m unittest discover -s tests -t . ;;
  *)
    echo '用法：run_tests.sh [--geometry]' >&2
    exit 2 ;;
esac
