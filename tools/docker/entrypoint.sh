#!/usr/bin/env bash
# Source ROS 2 Lyrical and the io_interfaces overlay, then run the command.
set -e
# shellcheck disable=SC1091
source /opt/ros/lyrical/setup.bash
# shellcheck disable=SC1091
source /ws/install/setup.bash
exec "$@"
