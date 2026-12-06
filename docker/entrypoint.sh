#!/bin/bash
set -e
source /catkin_ws/devel/setup.bash
# Unique ROS master port per container (parallel replications); default 11482.
export ROS_MASTER_PORT=${ROS_MASTER_PORT:-11482}
export ROS_MASTER_URI=http://localhost:${ROS_MASTER_PORT}
export ROS_HOSTNAME=localhost
exec "$@"
