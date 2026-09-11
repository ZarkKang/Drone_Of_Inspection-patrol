#!/bin/bash -l
set -e

ROOT="$HOME/Auto-planner/REAL_DRONE_400-main"
ACTIVE_MISSION="$ROOT/src/payload/uav_ground_bridge/config/active_mission.yaml"
ACTIVE_WAYPOINTS="$ROOT/src/payload/uav_ground_bridge/config/generated/active_planner_waypoints.yaml"
CHILD_PIDS=()

cleanup() {
    echo "Stopping all 3_active.sh child processes..."
    for pid in "${CHILD_PIDS[@]}"; do
        if kill -0 "$pid" >/dev/null 2>&1; then
            kill "$pid" >/dev/null 2>&1 || true
        fi
    done
}
trap cleanup EXIT INT TERM

die() {
    echo "ERROR: $*" >&2
    exit 1
}

check_not_running() {
    local patterns='3\.sh|mavros_node|fastlio_mapping|px4ctrl_node|ego_planner_node|traj_server|livox_ros_driver2_node'
    local running
    running=$(ps -ef | grep -E "$patterns" | grep -v grep | grep -v "$$" || true)
    if [ -n "$running" ]; then
        echo "Detected an existing flight system or core node:"
        echo "$running"
        die "Please stop the current flight system before starting 3_active.sh."
    fi
}

validate_task_files() {
    [ -f "$ACTIVE_MISSION" ] || die "Missing active mission file: $ACTIVE_MISSION"
    [ -f "$ACTIVE_WAYPOINTS" ] || die "Missing active planner waypoint file: $ACTIVE_WAYPOINTS"

    python3 - "$ACTIVE_MISSION" "$ACTIVE_WAYPOINTS" <<'PY'
import sys
import yaml

mission_path, waypoint_path = sys.argv[1], sys.argv[2]
with open(mission_path, "r", encoding="utf-8") as f:
    mission = yaml.safe_load(f) or {}
with open(waypoint_path, "r", encoding="utf-8") as f:
    waypoints = yaml.safe_load(f) or {}

points = waypoints.get("points")
if not isinstance(points, list) or len(points) < 1:
    raise SystemExit("active_planner_waypoints.yaml must contain at least one point.")
for idx, point in enumerate(points):
    if not isinstance(point, list) or len(point) != 5:
        raise SystemExit("point %d must be [x, y, z, yaw, time]." % idx)

print("Task id: %s" % mission.get("task_id", "UNKNOWN"))
print("Shelf order:")
for item in mission.get("shelves", []):
    print("  %s. %s %s" % (item.get("order", "?"), item.get("shelf_id", ""), item.get("shelf_name", "")))
print("Waypoint count: %d" % len(points))
PY
}

wait_for_topic() {
    local topic_name=$1
    local timeout_sec=$2
    local start_time
    start_time=$(date +%s)

    echo "Waiting for topic: $topic_name ..."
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

wait_for_rosservice() {
    local srv_name=$1
    local timeout_sec=$2
    local start_time
    start_time=$(date +%s)

    echo "Waiting for service: $srv_name ..."
    while true; do
        if rosservice list 2>/dev/null | grep -q "^${srv_name}$"; then
            echo "Service ready: $srv_name"
            return 0
        fi
        if [ $(( $(date +%s) - start_time )) -ge "$timeout_sec" ]; then
            echo "Timeout waiting for service: $srv_name"
            return 1
        fi
        sleep 0.2
    done
}

wait_for_roscore() {
    echo "Waiting for roscore ..."
    until rostopic list >/dev/null 2>&1; do
        sleep 0.2
    done
    echo "roscore is ready"
}

launch_bg() {
    echo "[START] $*"
    "$@" &
    CHILD_PIDS+=("$!")
}

report_ego_failure() {
    echo "EGO-Planner is not running."
    echo "Recent EGO roslaunch logs:"
    ls -lt "$HOME"/.ros/log/*/roslaunch-ubuntu-*.log 2>/dev/null | head -n 8 || true
    echo "Recent EGO node logs:"
    ls -lt "$HOME"/.ros/log/*/drone_0_ego_planner_node-*.log "$HOME"/.ros/log/*/drone_0_traj_server-*.log 2>/dev/null | head -n 8 || true
    local log
    log=$(ls -t "$HOME"/.ros/log/*/drone_0_ego_planner_node-*.log 2>/dev/null | head -n 1 || true)
    if [ -n "$log" ]; then
        echo "Last ego_planner_node log: $log"
        tail -n 80 "$log" || true
    fi
}

check_not_running
validate_task_files

echo "Using waypoint file: $ACTIVE_WAYPOINTS"
echo "This script does not arm, does not take off, and does not publish /traj_start_trigger."

source /opt/ros/noetic/setup.bash
source "$HOME/livox_ws/devel/setup.bash"
source "$ROOT/devel/setup.bash"
export ROS_PACKAGE_PATH="$ROOT/src:$HOME/livox_ws/src:${ROS_PACKAGE_PATH}"
export CMAKE_PREFIX_PATH="$ROOT/devel:$HOME/livox_ws/devel:${CMAKE_PREFIX_PATH}"
export PATH="$ROOT/devel/bin:$HOME/livox_ws/devel/bin:${PATH}"
export LD_LIBRARY_PATH="$ROOT/devel/lib:$HOME/livox_ws/devel/lib:${LD_LIBRARY_PATH}"

if ! rostopic list >/dev/null 2>&1; then
    roscore &
    CHILD_PIDS+=("$!")
    sleep 1
    wait_for_roscore
else
    echo "roscore already running"
fi

if [ -e /dev/ttyACM0 ]; then
    sudo -S -p "sudo password: " chmod 777 /dev/ttyACM0
fi

if ! ip -4 addr show dev eth0 | grep -q '192.168.2.50/24'; then
    die "Livox network address 192.168.2.50/24 is missing on eth0."
fi

launch_bg roslaunch mavros px4.launch
launch_bg roslaunch livox_ros_driver2 msg_MID360.launch
launch_bg roslaunch ego_planner rviz.launch

wait_for_topic "/mavros/state" 15
wait_for_rosservice "/mavros/cmd/command" 15
rosrun mavros mavcmd long 511 105 5000 0 0 0 0 0
sleep 0.3
rosrun mavros mavcmd long 511 31 5000 0 0 0 0 0
sleep 0.3

wait_for_topic "/livox/lidar" 15
launch_bg roslaunch fast_lio mapping_mid360.launch rviz:=false

if ! wait_for_topic "/Odometry" 20; then
    wait_for_topic "/Odom_high_freq" 20
fi

launch_bg roslaunch ego_planner single_run_in_exp.launch mode4_points_file:="$ACTIVE_WAYPOINTS"
sleep 5

echo "Loaded /mode4/points:"
rosparam get /mode4/points

python3 - "$ACTIVE_WAYPOINTS" <<'PY'
import subprocess
import sys
import yaml

waypoint_path = sys.argv[1]
with open(waypoint_path, "r", encoding="utf-8") as f:
    expected = (yaml.safe_load(f) or {}).get("points", [])
runtime_text = subprocess.check_output(["rosparam", "get", "/mode4/points"], text=True)
runtime = yaml.safe_load(runtime_text)
if runtime != expected:
    raise SystemExit("Runtime /mode4/points does not match active_planner_waypoints.yaml.")
print("Verified: /mode4/points matches active_planner_waypoints.yaml.")
PY

if ! rosnode list 2>/dev/null | grep -q '^/drone_0_ego_planner_node$'; then
    report_ego_failure
    die "EGO-Planner exited or failed to register."
fi
if ! rosnode list 2>/dev/null | grep -q '^/drone_0_traj_server$'; then
    report_ego_failure
    die "traj_server exited or failed to register."
fi

launch_bg roslaunch px4ctrl run_ctrl.launch

echo "3_active.sh started successfully."
echo "EGO-Planner is running and using: $ACTIVE_WAYPOINTS"
echo "No /traj_start_trigger was published by this script."

wait
