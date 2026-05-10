#!/usr/bin/env bash
# Start SLAM (and clamp) for every connected xv_sdk device.
# Run this *after* `roslaunch xv_sdk xv_sdk.launch` so the services exist.
#
# Usage (inside the container):
#   source /opt/ros/noetic/setup.bash && source /workspace/devel/setup.bash
#   slam_start_all
set -euo pipefail

mapfile -t SERIALS < <(rosservice list 2>/dev/null \
    | awk -F/ '/\/xv_sdk\/.*\/slam\/start$/ {print $3}' \
    | sort -u)

if [[ ${#SERIALS[@]} -eq 0 ]]; then
    echo "no xv_sdk devices with /slam/start found; is the driver running?" >&2
    exit 1
fi

for SN in "${SERIALS[@]}"; do
    echo "== ${SN} =="
    echo "  clamp/start : $(rosservice call /xv_sdk/${SN}/clamp/start 2>&1 | tr '\n' ' ')"
    echo "  slam/start  : $(rosservice call /xv_sdk/${SN}/slam/start  2>&1 | tr '\n' ' ')"
done

echo
echo "done. Now move each tracker ~30 cm side-to-side in front of a"
echo "textured scene for ~10 s to bootstrap VIO. Watch with:"
echo "    slam_monitor <serial>"
