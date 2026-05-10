#!/usr/bin/env bash
# Entrypoint: source ROS overlays, build user workspace on first run,
# then exec the requested command (defaults to an interactive bash).
set -e

ROS_DISTRO="${ROS_DISTRO:-noetic}"

# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash"
# shellcheck disable=SC1090
source "/opt/realsense_ros_ws/install/setup.bash" --extend

# Auto-build the user workspace if it has packages but no devel space yet.
if [ -d "/workspace/src" ] && [ -n "$(ls -A /workspace/src 2>/dev/null)" ] && \
   [ ! -f "/workspace/devel/setup.bash" ]; then
    echo "[entrypoint] Building /workspace with catkin_make ..."
    cd /workspace
    catkin_make -DCMAKE_BUILD_TYPE=Release -j"$(nproc)" || \
        echo "[entrypoint] catkin_make failed; drop into shell to debug."
fi

if [ -f "/workspace/devel/setup.bash" ]; then
    # shellcheck disable=SC1090
    source "/workspace/devel/setup.bash" --extend
fi

exec "$@"
