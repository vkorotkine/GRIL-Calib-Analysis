#!/bin/bash
set -e

# setup ros environment
source "/opt/ros/noetic/setup.bash"
source "/home/livox_ws/devel/setup.bash" 2>/dev/null || true
source "/home/catkin_ws/devel/setup.bash" 2>/dev/null || true

exec "$@"
