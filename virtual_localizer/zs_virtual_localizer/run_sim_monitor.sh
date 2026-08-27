#!/usr/bin/env bash
# 在宿主机上一键运行 sim_monitor.py
set -e
export ROS_DOMAIN_ID=112
source /opt/ros/humble/setup.bash
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
exec python3 "$DIR/sim_monitor.py" "$@"
