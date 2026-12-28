#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/jazzy/setup.bash
source /opt/ros_ws/install/setup.bash
export DISPLAY=:0

case "${SIM_STACK:-gazebo}" in
    gazebo)
        exec ros2 launch rtt_gazebo_sim sim_launch.py
        ;;
    slam)
        exec ros2 launch rtt_gazebo_sim sim_slam_launch.yaml rtabmap_viz:=true
        ;;
    *)
        echo "SIM_STACK must be 'gazebo' or 'slam'; got '${SIM_STACK}'." >&2
        exit 2
        ;;
esac
