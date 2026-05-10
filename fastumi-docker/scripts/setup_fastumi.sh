#!/usr/bin/env bash
# Clone the FastUMI_Data repository into the mounted catkin workspace and
# install its pip requirements. Run this *inside* the container, e.g.:
#
#   docker exec -it fastumi bash -lc '/workspace/../scripts/setup_fastumi.sh'
#
# or, if you copied the script in:
#   ./setup_fastumi.sh
set -e

WS=/workspace
SRC="${WS}/src"
REPO_URL="${FASTUMI_REPO:-https://github.com/YdingTeam/FastUMI_Data.git}"
REPO_DIR="${SRC}/FastUMI_Data"

mkdir -p "${SRC}"

if [ ! -d "${REPO_DIR}/.git" ]; then
    echo "[setup_fastumi] Cloning ${REPO_URL} ..."
    git clone "${REPO_URL}" "${REPO_DIR}"
else
    echo "[setup_fastumi] FastUMI_Data already present; pulling latest."
    git -C "${REPO_DIR}" pull --ff-only || true
fi

if [ -f "${REPO_DIR}/requirements.txt" ]; then
    echo "[setup_fastumi] Installing FastUMI Python requirements ..."
    python3 -m pip install --user --no-cache-dir -r "${REPO_DIR}/requirements.txt" || \
        echo "[setup_fastumi] Some pip packages failed; review output above."
fi

echo "[setup_fastumi] Building catkin workspace ..."
cd "${WS}"
# shellcheck disable=SC1090
source /opt/ros/noetic/setup.bash
# shellcheck disable=SC1090
source /opt/realsense_ros_ws/install/setup.bash --extend
catkin_make -DCMAKE_BUILD_TYPE=Release -j"$(nproc)"

cat <<'EOF'

[setup_fastumi] Done.

Next steps (each in its own shell inside the container):

    # 1) start ROS master
    roscore

    # 2) start RealSense T265
    roslaunch realsense2_camera rs_t265.launch

    # 3) start GoPro / USB camera
    roslaunch usb_cam usb_cam-test.launch

    # 4) visualise
    rviz

    # 5) data collection (edit the save path first)
    cd /workspace/src/FastUMI_Data
    python3 data_collection.py
EOF
