#!/usr/bin/env python3
"""Bridge the xv_sdk SLAM pose topic into the TF tree.

The XVSDK ROS wrapper publishes the live tracker pose as
`xv_sdk/PoseStampedConfidence` on `/xv_sdk/<uuid>/slam/pose` but never
emits it on /tf. This node subscribes to that topic, extracts the
embedded geometry_msgs/PoseStamped, and rebroadcasts it as a TF from
the message's `header.frame_id` (typically `<uuid>/map_optical_frame`)
to a child frame (default `lumos_frame`). RViz can then draw the
tracker's motion directly.

Params (private):
  ~pose_topic  (str)  : PoseStampedConfidence topic to subscribe to
  ~child_frame (str)  : name of the moving frame to broadcast
  ~parent_frame (str) : override parent frame; if empty, use the
                        pose message's header.frame_id
"""
import math

import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from xv_sdk.msg import PoseStampedConfidence


# Sanity cap on position magnitude. Any real hand motion sits under a few
# meters; the Lumos SLAM occasionally emits garbage like 1e+85 m when it
# diverges, which crashes RViz via Ogre AABB overflow. Drop those frames.
POSITION_SANE_MAX_M = 1000.0


class PoseToTF:
    def __init__(self) -> None:
        self.pose_topic = rospy.get_param("~pose_topic")
        self.child_frame = rospy.get_param("~child_frame", "lumos_frame")
        self.parent_frame = rospy.get_param("~parent_frame", "")

        self.broadcaster = tf2_ros.TransformBroadcaster()
        self.sub = rospy.Subscriber(
            self.pose_topic, PoseStampedConfidence, self._on_pose, queue_size=10
        )
        self._dropped = 0
        self._dropped_logged_at = rospy.Time(0)
        rospy.loginfo(
            "[pose_to_tf] subscribing %s -> TF(%s -> %s)",
            self.pose_topic,
            self.parent_frame or "<pose.header.frame_id>",
            self.child_frame,
        )

    @staticmethod
    def _sane(v: float) -> bool:
        return math.isfinite(v) and abs(v) <= POSITION_SANE_MAX_M

    def _on_pose(self, msg: PoseStampedConfidence) -> None:
        ps = msg.poseMsg
        px, py, pz = ps.pose.position.x, ps.pose.position.y, ps.pose.position.z
        if not (self._sane(px) and self._sane(py) and self._sane(pz)):
            self._dropped += 1
            now = rospy.Time.now()
            # Warn at most once every 5 seconds so we don't flood logs.
            if (now - self._dropped_logged_at).to_sec() > 5.0:
                rospy.logwarn_throttle(
                    5.0,
                    "[pose_to_tf] dropping insane SLAM pose "
                    "(%.3g, %.3g, %.3g); total dropped=%d. "
                    "SLAM has not converged — move the device or reset SLAM.",
                    px, py, pz, self._dropped,
                )
                self._dropped_logged_at = now
            return

        tfs = TransformStamped()
        tfs.header.stamp = ps.header.stamp if ps.header.stamp != rospy.Time(0) else rospy.Time.now()
        tfs.header.frame_id = self.parent_frame or ps.header.frame_id
        tfs.child_frame_id = self.child_frame
        tfs.transform.translation.x = px
        tfs.transform.translation.y = py
        tfs.transform.translation.z = pz
        q = ps.pose.orientation
        if q.x == 0 and q.y == 0 and q.z == 0 and q.w == 0:
            q.w = 1.0
        tfs.transform.rotation = q
        self.broadcaster.sendTransform(tfs)


def main() -> None:
    rospy.init_node("pose_to_tf")
    PoseToTF()
    rospy.spin()


if __name__ == "__main__":
    main()
