#!/usr/bin/env bash
# Live one-line SLAM status. Useful for verifying VIO bootstraps as you
# move the Lumos. Usage:
#   source /opt/ros/noetic/setup.bash && source /workspace/devel/setup.bash
#   slam_monitor            # auto-detect serial
#   slam_monitor 250801DR48FP25002624
set -euo pipefail

UUID="${1:-}"
if [[ -z "$UUID" ]]; then
  UUID="$(rostopic list 2>/dev/null | awk -F/ '/\/xv_sdk\/.*\/slam\/pose$/ {print $3; exit}')"
fi
if [[ -z "$UUID" ]]; then
  echo "no xv_sdk slam/pose topic found; is the driver running?" >&2
  exit 1
fi

echo "monitoring /xv_sdk/$UUID/slam/pose  (Ctrl-C to stop)"
echo
python3 - "$UUID" <<'PY'
import sys, rospy
from xv_sdk.msg import PoseStampedConfidence
uuid = sys.argv[1]
rospy.init_node("slam_monitor", anonymous=True, disable_signals=True)
last_print = [0.0]
def cb(msg):
    now = rospy.Time.now().to_sec()
    if now - last_print[0] < 0.2:  # throttle to 5 Hz
        return
    last_print[0] = now
    p = msg.poseMsg.pose.position
    c = msg.confidence
    status = "LOCKED" if c > 0 else "waiting"
    sys.stdout.write(f"\rconfidence={c:5.2f}  pos=({p.x:+7.3f}, {p.y:+7.3f}, {p.z:+7.3f}) m  [{status}]   ")
    sys.stdout.flush()
rospy.Subscriber(f"/xv_sdk/{uuid}/slam/pose", PoseStampedConfidence, cb, queue_size=1)
try:
    rospy.spin()
except KeyboardInterrupt:
    print()
PY
