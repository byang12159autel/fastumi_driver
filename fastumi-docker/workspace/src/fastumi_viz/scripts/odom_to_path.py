#!/usr/bin/env python3
"""Accumulate Odometry/PoseStamped samples into a nav_msgs/Path.

RViz's Odometry display only draws an arrow for the *current* pose, which
makes it impossible to see the trajectory the operator has traced so far.
This node listens to either a nav_msgs/Odometry topic (default) or a
geometry_msgs/PoseStamped topic (used by the FastUMI Pro Lumos / xv_sdk
wrapper) and republishes a growing Path that RViz can render in 3D.

Params (private):
  ~odom_topic   (str,   default: /camera/odom/sample)  set "" to disable
  ~pose_topic   (str,   default: "")                   set to e.g.
                                /xv_sdk/xv_dev/slam/pose for Lumos
  ~path_topic   (str,   default: /fastumi/trajectory)
  ~frame_id     (str,   default: camera_odom_frame)
  ~max_poses    (int,   default: 5000)
  ~min_dist     (float, default: 0.005)
"""
import collections
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path


class PathAccumulator:
    def __init__(self):
        self.odom_topic = rospy.get_param("~odom_topic", "/camera/odom/sample")
        self.pose_topic = rospy.get_param("~pose_topic", "")
        self.path_topic = rospy.get_param("~path_topic", "/fastumi/trajectory")
        self.frame_id = rospy.get_param("~frame_id", "camera_odom_frame")
        self.max_poses = int(rospy.get_param("~max_poses", 5000))
        self.min_dist = float(rospy.get_param("~min_dist", 0.005))

        self.poses = collections.deque(maxlen=self.max_poses)
        self.last_xyz = None
        self.pub = rospy.Publisher(self.path_topic, Path, queue_size=1, latch=True)

        if self.odom_topic:
            rospy.Subscriber(self.odom_topic, Odometry, self._on_odom, queue_size=50)
            rospy.loginfo("[odom_to_path] subscribed Odometry: %s", self.odom_topic)
        if self.pose_topic:
            rospy.Subscriber(self.pose_topic, PoseStamped, self._on_pose, queue_size=50)
            rospy.loginfo("[odom_to_path] subscribed PoseStamped: %s", self.pose_topic)

        rospy.loginfo(
            "[odom_to_path] -> %s  (frame=%s, max=%d, min_dist=%.3fm)",
            self.path_topic, self.frame_id, self.max_poses, self.min_dist,
        )

    def _push(self, header, pose):
        p = pose.position
        if self.last_xyz is not None:
            dx, dy, dz = (
                p.x - self.last_xyz[0],
                p.y - self.last_xyz[1],
                p.z - self.last_xyz[2],
            )
            if (dx * dx + dy * dy + dz * dz) < (self.min_dist * self.min_dist):
                return
        self.last_xyz = (p.x, p.y, p.z)

        ps = PoseStamped()
        ps.header = header
        ps.pose = pose
        self.poses.append(ps)

        path = Path()
        path.header.stamp = header.stamp
        path.header.frame_id = self.frame_id
        path.poses = list(self.poses)
        self.pub.publish(path)

    def _on_odom(self, msg: Odometry) -> None:
        self._push(msg.header, msg.pose.pose)

    def _on_pose(self, msg: PoseStamped) -> None:
        self._push(msg.header, msg.pose)


def main() -> None:
    rospy.init_node("odom_to_path")
    PathAccumulator()
    rospy.spin()


if __name__ == "__main__":
    main()
