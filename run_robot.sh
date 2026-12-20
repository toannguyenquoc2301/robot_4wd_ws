#!/usr/bin/env bash
set -e
cd "$HOME/robot_4wd_ws"
source /opt/ros/jazzy/setup.bash
source "$PWD/install/local_setup.bash"
export ROS_DOMAIN_ID=20
exec ros2 run yahboom_4wd start "$@"
