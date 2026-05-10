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

# Install XVSDK on first launch if missing. The .deb lives on the host
# bind-mount /opt/fastumi_sdk so it survives image rebuilds; libxvsdk.so
# in /usr/lib does NOT survive `--rm`, so re-run setup_lumos when the
# library is gone. setup_lumos itself is idempotent and quick on no-op.
if [ ! -f /usr/lib/libxvsdk.so ] && [ -d /opt/fastumi_sdk/xv/sdk ]; then
    echo "[entrypoint] XVSDK not installed, running setup_lumos ..."
    /usr/local/bin/setup_lumos || \
        echo "[entrypoint] setup_lumos failed; drop into shell to debug."
fi

exec "$@"
