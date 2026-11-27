#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
source /opt/ros/jazzy/setup.bash
exec colcon build --symlink-install --packages-up-to irb120_control irb120_rviz_panel "$@"
