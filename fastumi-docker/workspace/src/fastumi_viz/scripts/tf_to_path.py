#!/usr/bin/env python3
"""Turn a moving TF frame into a growing nav_msgs/Path.

Every driver publishes poses on slightly different topics, but if the
tracker is working at all its tool pose will also be broadcast on /tf.
This node looks up parent -> child at a fixed rate and appends the
translation to a Path that RViz can display as a continuous trajectory
line — independent of whether the driver emits Odometry, PoseStamped,
TransformStamped, or nothing at all on a user-facing topic.

Params (private):
  ~parent_frame  (str,   default: map)
  ~child_frame   (str,   default: tool_frame)
  ~path_topic    (str,   default: /fastumi/trajectory)
  ~rate_hz       (float, default: 60.0)
  ~min_dist      (float, default: 0.005)   metres between stored poses
  ~max_poses     (int,   default: 5000)
"""
import collections
import rospy
import tf2_ros
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path


class TFToPath:
    def __init__(self) -> None:
        self.parent = rospy.get_param("~parent_frame", "map")
        self.child = rospy.get_param("~child_frame", "tool_frame")
        self.path_topic = rospy.get_param("~path_topic", "/fastumi/trajectory")
        self.rate_hz = float(rospy.get_param("~rate_hz", 60.0))
        self.min_dist = float(rospy.get_param("~min_dist", 0.005))
        self.max_poses = int(rospy.get_param("~max_poses", 5000))

        self.buffer = tf2_ros.Buffer(rospy.Duration(10.0))
        self.listener = tf2_ros.TransformListener(self.buffer)

        self.poses = collections.deque(maxlen=self.max_poses)
        self.last_xyz = None

        self.pub = rospy.Publisher(self.path_topic, Path, queue_size=1, latch=True)
        rospy.loginfo(
            "[tf_to_path] %s -> %s  @ %.0f Hz  min_dist=%.3fm  pub=%s",
            self.parent, self.child, self.rate_hz, self.min_dist, self.path_topic,
        )

    def spin(self) -> None:
        rate = rospy.Rate(self.rate_hz)
        first_ok = False
        while not rospy.is_shutdown():
            try:
                tf = self.buffer.lookup_transform(
                    self.parent, self.child, rospy.Time(0), rospy.Duration(0.05)
                )
            except (tf2_ros.LookupException,
                    tf2_ros.ConnectivityException,
                    tf2_ros.ExtrapolationException) as exc:
                if not first_ok:
                    rospy.logwarn_throttle(
                        2.0, "[tf_to_path] waiting for %s -> %s (%s)",
                        self.parent, self.child, type(exc).__name__,
                    )
                rate.sleep()
                continue
            first_ok = True

            t = tf.transform.translation
            if self.last_xyz is not None:
                dx, dy, dz = t.x - self.last_xyz[0], t.y - self.last_xyz[1], t.z - self.last_xyz[2]
                if (dx * dx + dy * dy + dz * dz) < (self.min_dist * self.min_dist):
                    rate.sleep()
                    continue
            self.last_xyz = (t.x, t.y, t.z)

            ps = PoseStamped()
            ps.header = tf.header
            ps.pose.position.x = t.x
            ps.pose.position.y = t.y
            ps.pose.position.z = t.z
            ps.pose.orientation = tf.transform.rotation
            self.poses.append(ps)

            path = Path()
            path.header.stamp = tf.header.stamp
            path.header.frame_id = self.parent
            path.poses = list(self.poses)
            self.pub.publish(path)

            rate.sleep()


def main() -> None:
    rospy.init_node("tf_to_path")
    TFToPath().spin()


if __name__ == "__main__":
    main()
