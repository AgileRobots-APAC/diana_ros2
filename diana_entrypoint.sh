#!/bin/bash
set -e

# Setup ROS environment
source /opt/ros/$ROS_DISTRO/setup.bash

# Clone dependencies into the workspace
vcs import /ros2_ws/src < /ros2_ws/src/dependency.repos --recursive --skip-existing

exec "$@"