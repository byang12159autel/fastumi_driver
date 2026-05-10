#!/usr/bin/env bash
#
# configure_lumos.sh — retarget the fastumi-docker config at a different
# FastUMI Pro Lumos (XVisio tracker). The XVSDK 3.x driver namespaces
# every topic/service/TF frame under the device's full serial number,
# so changing trackers means updating that serial in three files:
#
#   1. workspace/src/xv_sdk/config/default.yaml  — SLAM auto-start
#   2. workspace/src/fastumi_viz/launch/lumos_viz.launch — device_uuid arg
#   3. workspace/src/fastumi_viz/rviz/lumos.rviz — Path/Image topics + Fixed Frame
#
# Usage (auto-detect the currently connected Lumos):
#   ./scripts/configure_lumos.sh
# Usage (explicit serial):
#   ./scripts/configure_lumos.sh 250801DR48FP25009999
#
# Auto-detect requires the Lumos to be plugged in. It reads the USB
# device's iSerial from lsusb -v (vendor id 040e). If multiple XVisio
# devices are present, the first match wins — pass the serial
# explicitly in that case.
set -euo pipefail

HERE="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

# Locate the ROS workspace. Priority:
#   1. $FASTUMI_WS env var
#   2. ../workspace relative to this script (host checkout layout)
#   3. /workspace (default bind-mount inside the container)
if [[ -n "${FASTUMI_WS:-}" ]]; then
  WS="$FASTUMI_WS"
elif [[ -d "$HERE/../workspace/src/xv_sdk" ]]; then
  WS="$(cd -- "$HERE/../workspace" && pwd)"
elif [[ -d "/workspace/src/xv_sdk" ]]; then
  WS="/workspace"
else
  echo "[configure_lumos] could not locate workspace. Set FASTUMI_WS=/path/to/workspace" >&2
  exit 1
fi

YAML="$WS/src/xv_sdk/config/default.yaml"
LAUNCH="$WS/src/fastumi_viz/launch/lumos_viz.launch"
RVIZ="$WS/src/fastumi_viz/rviz/lumos.rviz"

for f in "$YAML" "$LAUNCH" "$RVIZ"; do
  [[ -f "$f" ]] || { echo "[configure_lumos] missing file: $f" >&2; exit 1; }
done

detect_serial() {
  if ! command -v lsusb >/dev/null 2>&1; then
    echo "[configure_lumos] lsusb not installed; install usbutils or pass serial explicitly" >&2
    return 1
  fi
  local serial
  serial="$(lsusb -v -d 040e: 2>/dev/null | awk '/iSerial/ {print $3; exit}')" || true
  if [[ -z "${serial:-}" ]]; then
    echo "[configure_lumos] no XVisio device (USB vendor 040e) found. Plug in the Lumos, or pass serial as an argument." >&2
    return 1
  fi
  echo "$serial"
}

NEW_SERIAL="${1:-}"
if [[ -z "$NEW_SERIAL" ]]; then
  echo "[configure_lumos] auto-detecting Lumos serial over USB..."
  NEW_SERIAL="$(detect_serial)"
fi

if [[ ! "$NEW_SERIAL" =~ ^[A-Za-z0-9_-]+$ ]]; then
  echo "[configure_lumos] refusing invalid serial: $NEW_SERIAL" >&2
  exit 1
fi

# Collect every serial that currently appears in any of the three files.
# The three files can drift (e.g. someone edits the yaml by hand and forgets
# the launch/rviz), so we process each file against its own old serial.
collect_old() {
  local file="$1" pattern
  # FastUMI Lumos serials are always 20 alphanumerics (e.g. 250801DR48FP25002624).
  pattern='[A-Z0-9]{20,}'
  grep -oE "$pattern" "$file" 2>/dev/null | sort -u || true
}

declare -A FOUND_SERIALS=()
for f in "$YAML" "$LAUNCH" "$RVIZ"; do
  while read -r s; do
    [[ -n "$s" && "$s" != "$NEW_SERIAL" ]] && FOUND_SERIALS["$s"]=1
  done < <(collect_old "$f")
done

if [[ ${#FOUND_SERIALS[@]} -eq 0 ]]; then
  echo "[configure_lumos] all files already use $NEW_SERIAL — nothing to do."
  exit 0
fi

echo "[configure_lumos] target serial:  $NEW_SERIAL"
echo "[configure_lumos] stale serials:  ${!FOUND_SERIALS[*]}"

# Replace each stale serial with the new one across every config file.
for f in "$YAML" "$LAUNCH" "$RVIZ"; do
  changed=0
  for old in "${!FOUND_SERIALS[@]}"; do
    if grep -q "$old" "$f"; then
      sed -i "s|${old}|${NEW_SERIAL}|g" "$f"
      changed=1
    fi
  done
  if [[ $changed -eq 1 ]]; then
    echo "[configure_lumos] updated $f"
  else
    echo "[configure_lumos] unchanged $f"
  fi
done

cat <<EOF
[configure_lumos] Done. If your host container is already running, rebuild and relaunch:

  docker exec fastumi bash -lc 'source /opt/ros/noetic/setup.bash && cd /workspace && catkin_make'
  docker exec fastumi bash -c 'pkill -9 -f "roslaunch|xv_sdk|rviz|pose_to_tf|tcp_tf"'
  docker exec -d -e DISPLAY=\$DISPLAY fastumi bash -lc \\
      'source /opt/ros/noetic/setup.bash && source /workspace/devel/setup.bash && roslaunch fastumi_viz lumos_viz.launch'
EOF
