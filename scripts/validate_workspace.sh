#!/usr/bin/env bash
# Copyright 2026 PickNik Inc. Licensed under BSD-3-Clause.
# Run from the workspace root with the ROS / MoveIt Pro overlay sourced.
set -euo pipefail
mapfile -t package_paths < <(python3 -c 'import yaml; print("\n".join(yaml.safe_load(open("colcon-defaults.yaml"))["build"]["base-paths"]))')
if [ "${1:-}" = dependencies ]; then
  rosdep install --from-paths "${package_paths[@]}" --ignore-src -q -y
  exit
fi
export COLCON_DEFAULTS_FILE="$PWD/colcon-defaults.yaml"
colcon build --event-handlers console_direct+
set +u
source install/setup.bash
set -u
colcon test --packages-select so101_follower_mock so101_follower_sim so101_follower_hw --event-handlers console_direct+
colcon test-result --verbose
