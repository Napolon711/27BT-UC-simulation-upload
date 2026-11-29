#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /home/chengdong/27BT-UC/install/setup.bash
exec /usr/bin/python3 "$(dirname "$0")/adapter.py" "$@"
