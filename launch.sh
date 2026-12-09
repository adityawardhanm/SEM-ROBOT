#!/usr/bin/env bash
set -u
set -o pipefail

ROS_DISTRO="humble"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

set +u
source "/opt/ros/${ROS_DISTRO}/setup.bash" || true
set -u

export TURTLEBOT3_MODEL="${TURTLEBOT3_MODEL:-burger}"

_TB3_MODELS="/opt/ros/${ROS_DISTRO}/share/turtlebot3_gazebo/models"
export GAZEBO_MODEL_PATH="${GAZEBO_MODEL_PATH:+${GAZEBO_MODEL_PATH}:}${_TB3_MODELS}"

export LIBGL_ALWAYS_SOFTWARE="${LIBGL_ALWAYS_SOFTWARE:-0}"
export SVGA_VGPU10="${SVGA_VGPU10:-0}"

WS_ROOT="${SCRIPT_DIR}/.ros2_ws"
mkdir -p "${WS_ROOT}/src"
[[ -e "${WS_ROOT}/src/SEM_ROBOT" ]] || ln -sfn "${SCRIPT_DIR}" "${WS_ROOT}/src/SEM_ROBOT"

cd "$WS_ROOT"
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release --packages-select SEM_ROBOT

set +u
source "${WS_ROOT}/install/setup.bash" || true
set -u

pkill -9 -f gzserver 2>/dev/null || true
pkill -9 -f gzclient 2>/dev/null || true
rm -f /tmp/gazebo-* /tmp/.gazebo-* 2>/dev/null || true
sleep 2

exec ros2 launch SEM_ROBOT simulation.launch.py use_sim_time:=true
