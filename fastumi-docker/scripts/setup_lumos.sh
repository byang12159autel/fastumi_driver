#!/usr/bin/env bash
# One-shot installer for the FastUMI Pro Lumos (XVisio) stack inside the
# container. Equivalent to xv/scripts/install-ros1.sh from the hardware
# SDK, but adapted for our containerised workspace.
#
# Run once after `./run.sh`:
#
#   sudo /opt/fastumi_sdk/../scripts/setup_lumos.sh             # uses latest .deb
#   sudo /opt/fastumi_sdk/../scripts/setup_lumos.sh 20260312    # specific release
#
# Prerequisites in the container:
#   - /opt/fastumi_sdk is a read-only mount of FastUMI_Hardware_SDK
#   - /workspace is the catkin workspace bind-mounted from the host
set -e

if [ "$(id -u)" -ne 0 ]; then
    echo "[setup_lumos] re-running with sudo ..."
    exec sudo -E "$0" "$@"
fi

SDK_ROOT="${FASTUMI_SDK_DIR:-/opt/fastumi_sdk}"
WS=/workspace
USER_NAME="${SUDO_USER:-fastumi}"

if [ ! -d "${SDK_ROOT}/xv" ]; then
    echo "[setup_lumos] ERROR: ${SDK_ROOT}/xv not found."
    echo "                Did you mount FastUMI_Hardware_SDK into the container?"
    exit 1
fi

# ---- 1. pick which xvsdk .deb to install ----------------------------------
RELEASE="${1:-}"
if [ -n "${RELEASE}" ]; then
    DEB="$(ls "${SDK_ROOT}/xv/sdk/${RELEASE}"/XVSDK_focal_amd64*.deb 2>/dev/null | head -n1 || true)"
else
    DEB="$(ls -1 "${SDK_ROOT}"/xv/sdk/*/XVSDK_focal_amd64*.deb 2>/dev/null | sort | tail -n1 || true)"
fi

if [ -z "${DEB}" ] || [ ! -f "${DEB}" ]; then
    echo "[setup_lumos] ERROR: no XVSDK_focal_amd64*.deb found under ${SDK_ROOT}/xv/sdk/"
    exit 1
fi

echo "[setup_lumos] using SDK: ${DEB}"

# ---- 2. udev rule (the bind-mounted /run/udev/rules.d on host wins, but
#         install it inside the container too for clarity) ------------------
install -m 0644 "${SDK_ROOT}/xv/scripts/99-xvisio.rules" /etc/udev/rules.d/99-xvisio.rules
udevadm control --reload-rules 2>/dev/null || true
udevadm trigger 2>/dev/null || true

# ---- 3. install xvsdk .deb ------------------------------------------------
if dpkg -s xvsdk >/dev/null 2>&1; then
    echo "[setup_lumos] xvsdk already installed; reinstalling to be safe."
fi
apt-get update
dpkg -i "${DEB}" || apt-get install -y --fix-broken
ldconfig

# ---- 4. drop the xv_sdk ROS wrapper into the workspace --------------------
mkdir -p "${WS}/src"
if [ -d /usr/share/ros-wrapper/xv_sdk ]; then
    rsync -a --delete /usr/share/ros-wrapper/xv_sdk/ "${WS}/src/xv_sdk/"
    chown -R "${USER_NAME}:${USER_NAME}" "${WS}/src/xv_sdk"
else
    echo "[setup_lumos] WARN: /usr/share/ros-wrapper/xv_sdk not present; was the deb installed?"
fi

# ---- 5. catkin_make as the workspace owner --------------------------------
sudo -u "${USER_NAME}" -H bash -lc "
    set -e
    source /opt/ros/noetic/setup.bash
    [ -f /opt/realsense_ros_ws/install/setup.bash ] && \
        source /opt/realsense_ros_ws/install/setup.bash --extend
    cd ${WS}
    rosdep install --from-paths src --ignore-src -r -y || true
    catkin_make -DCMAKE_BUILD_TYPE=Release \
                -DXVSDK_INCLUDE_DIRS=/usr/include/xvsdk \
                -DXVSDK_LIBRARIES=/usr/lib/libxvsdk.so \
                -j\$(nproc)
"

cat <<EOF

[setup_lumos] Done. To use:

    source /workspace/devel/setup.bash
    roslaunch xv_sdk xv_sdk.launch

For a live RViz view of the Lumos pose + camera:

    roslaunch fastumi_viz lumos_viz.launch

If your tracker isn't detected, check with:
    lsusb | grep 040e        # XVisio vendor id
    rosrun xv_sdk xv_sdk_node # direct sanity check
EOF
