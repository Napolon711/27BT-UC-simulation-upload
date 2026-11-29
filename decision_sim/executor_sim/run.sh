#!/usr/bin/env bash
# Executor probe entry. Requires a local ROS 2 setup and a built decision
# workspace install (this bundle ships the simulation side only).
# Override ROS_SETUP / DECISION_INSTALL when they live elsewhere.
set -eo pipefail
source "${ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
source "${DECISION_INSTALL:-/home/chengdong/27BT-UC/install}/setup.bash"
exec python3 "$(dirname "$0")/adapter.py" "$@"
