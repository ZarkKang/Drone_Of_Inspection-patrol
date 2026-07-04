#!/bin/bash -l
set -e

ROOT="$HOME/Auto-planner/REAL_DRONE_400-main"
CHILD_PIDS=()

cleanup() {
    echo "Stopping recorder child processes..."
    for pid in "${CHILD_PIDS[@]}"; do
        if kill -0 "$pid" >/dev/null 2>&1; then
            kill "$pid" >/dev/null 2>&1 || true
        fi
    done
}
trap cleanup EXIT INT TERM

source /opt/ros/noetic/setup.bash
if [ -f "$HOME/livox_ws/devel/setup.bash" ]; then
    source "$HOME/livox_ws/devel/setup.bash"
fi
source "$ROOT/devel/setup.bash"

wait_for_roscore() {
    until rostopic list >/dev/null 2>&1; do
        sleep 0.2
    done
}

wait_for_topic() {
    local topic_name="$1"
    local timeout_sec="$2"
    local start_time
    start_time=$(date +%s)
    echo "Waiting for topic: $topic_name"
    while true; do
        if rostopic list 2>/dev/null | grep -q "^${topic_name}$"; then
            echo "Topic ready: $topic_name"
            return 0
        fi
        if [ $(( $(date +%s) - start_time )) -ge "$timeout_sec" ]; then
            echo "Timeout waiting for topic: $topic_name"
            return 1
        fi
        sleep 0.2
    done
}

if ! rostopic list >/dev/null 2>&1; then
    roscore &
    CHILD_PIDS+=("$!")
    wait_for_roscore
else
    echo "roscore already running"
fi

roslaunch livox_ros_driver2 msg_MID360.launch &
CHILD_PIDS+=("$!")

wait_for_topic "/livox/lidar" 20

roslaunch fast_lio mapping_mid360.launch rviz:=false &
CHILD_PIDS+=("$!")

wait_for_topic "/Odom_high_freq" 30

rosrun uav_ground_bridge shelf_waypoint_recorder.py \
    _odom_topic:=/Odom_high_freq \
    _shelves_file:="$ROOT/src/payload/uav_ground_bridge/config/shelves.yaml"
