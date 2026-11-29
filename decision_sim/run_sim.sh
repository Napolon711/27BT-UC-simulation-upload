#!/usr/bin/env bash
set -e
source /opt/ros/jazzy/setup.bash
BUNDLE_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
: "${DECISION_ROOT:?Set DECISION_ROOT to a separate ROS decision checkout}"
source "$DECISION_ROOT/install/setup.bash"
export ARENA_ROOT="${ARENA_ROOT:-$BUNDLE_ROOT/arena1_sim}"
exec python3 "$BUNDLE_ROOT/decision_sim/tools/run_interface_sim.py" "$@"
