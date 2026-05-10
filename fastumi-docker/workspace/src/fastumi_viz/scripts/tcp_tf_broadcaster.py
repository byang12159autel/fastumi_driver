#!/usr/bin/env python3
"""Broadcast a static transform from the T265 pose frame to the gripper TCP.

FastUMI's data pipeline applies an x/z offset to convert the raw T265
trajectory into the Tool Center Point trajectory (see config.json:
`offset` and `distances.flange_to_tcp`). For *visualization* we publish
that same offset as a static TF so RViz can show the actual gripper tip
moving around — not just the tracker that's mounted above it.

Params (private):
  ~parent_frame (str,   default: camera_pose_frame)
  ~child_frame  (str,   default: tcp_link)
  ~offset_x     (float, default: 0.0)   metres
  ~offset_y     (float, default: 0.0)
  ~offset_z     (float, default: 0.10)  metres (typical FastUMI flange→TCP)
  ~roll/~pitch/~yaw (float, default: 0)  radians, applied as RPY
"""
import math
import rospy
from geometry_msgs.msg import TransformStamped
import tf2_ros


def quat_from_rpy(roll: float, pitch: float, yaw: float):
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return (
        sr * cp * cy - cr * sp * sy,  # x
        cr * sp * cy + sr * cp * sy,  # y
        cr * cp * sy - sr * sp * cy,  # z
        cr * cp * cy + sr * sp * sy,  # w
    )


def main() -> None:
    rospy.init_node("tcp_tf_broadcaster")

    parent = rospy.get_param("~parent_frame", "camera_pose_frame")
    child = rospy.get_param("~child_frame", "tcp_link")
    ox = float(rospy.get_param("~offset_x", 0.0))
    oy = float(rospy.get_param("~offset_y", 0.0))
    oz = float(rospy.get_param("~offset_z", 0.10))
    roll = float(rospy.get_param("~roll", 0.0))
    pitch = float(rospy.get_param("~pitch", 0.0))
    yaw = float(rospy.get_param("~yaw", 0.0))

    qx, qy, qz, qw = quat_from_rpy(roll, pitch, yaw)

    br = tf2_ros.StaticTransformBroadcaster()
    tf_msg = TransformStamped()
    tf_msg.header.stamp = rospy.Time.now()
    tf_msg.header.frame_id = parent
    tf_msg.child_frame_id = child
    tf_msg.transform.translation.x = ox
    tf_msg.transform.translation.y = oy
    tf_msg.transform.translation.z = oz
    tf_msg.transform.rotation.x = qx
    tf_msg.transform.rotation.y = qy
    tf_msg.transform.rotation.z = qz
    tf_msg.transform.rotation.w = qw

    br.sendTransform(tf_msg)
    rospy.loginfo(
        "[tcp_tf_broadcaster] %s -> %s  xyz=(%.3f,%.3f,%.3f)  rpy=(%.2f,%.2f,%.2f)",
        parent, child, ox, oy, oz, roll, pitch, yaw,
    )
    rospy.spin()


if __name__ == "__main__":
    main()
