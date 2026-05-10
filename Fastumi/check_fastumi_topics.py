#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
B 机验证脚本：订阅 /fastumi_teleop/* 四个话题，打印收到的位姿和夹爪数据，
用于确认 A 机发来的数据是否正确到达 B 机。

用法（B 机，ROS2 环境）：
  source /opt/ros/humble/setup.bash
  python3 check_fastumi_topics.py

会每秒汇总打印一次当前收到的左右臂位姿和左右夹爪值，并显示各话题接收频率（Hz）。
"""
import sys
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float64


class CheckNode(Node):
    def __init__(self):
        super().__init__("fastumi_topic_check")
        self.left_pose = None
        self.right_pose = None
        self.left_clamp = None
        self.right_clamp = None
        self._count_left_pose = 0
        self._count_right_pose = 0
        self._count_left_clamp = 0
        self._count_right_clamp = 0
        self.create_subscription(
            PoseStamped, "/fastumi_teleop/left_pose", self._cb_left_pose, 10
        )
        self.create_subscription(
            PoseStamped, "/fastumi_teleop/right_pose", self._cb_right_pose, 10
        )
        self.create_subscription(
            Float64, "/fastumi_teleop/left_clamp", self._cb_left_clamp, 10
        )
        self.create_subscription(
            Float64, "/fastumi_teleop/right_clamp", self._cb_right_clamp, 10
        )
        self.timer = self.create_timer(1.0, self._print_summary)
        self.get_logger().info("已订阅 /fastumi_teleop/*，每秒打印一次汇总与接收频率（Ctrl+C 退出）")

    def _cb_left_pose(self, msg):
        self.left_pose = msg
        self._count_left_pose += 1

    def _cb_right_pose(self, msg):
        self.right_pose = msg
        self._count_right_pose += 1

    def _cb_left_clamp(self, msg):
        self.left_clamp = msg.data
        self._count_left_clamp += 1

    def _cb_right_clamp(self, msg):
        self.right_clamp = msg.data
        self._count_right_clamp += 1

    def _print_summary(self):
        lines = []
        if self.left_pose:
            p = self.left_pose.pose.position
            q = self.left_pose.pose.orientation
            lines.append(
                f"左臂: pos=({p.x:.3f},{p.y:.3f},{p.z:.3f}) "
                f"quat=({q.x:.3f},{q.y:.3f},{q.z:.3f},{q.w:.3f})"
            )
        else:
            lines.append("左臂: (无数据)")
        if self.right_pose:
            p = self.right_pose.pose.position
            q = self.right_pose.pose.orientation
            lines.append(
                f"右臂: pos=({p.x:.3f},{p.y:.3f},{p.z:.3f}) "
                f"quat=({q.x:.3f},{q.y:.3f},{q.z:.3f},{q.w:.3f})"
            )
        else:
            lines.append("右臂: (无数据)")
        left_c = f"{self.left_clamp:.3f}" if self.left_clamp is not None else "-"
        right_c = f"{self.right_clamp:.3f}" if self.right_clamp is not None else "-"
        lines.append(f"左夹爪: {left_c}  右夹爪: {right_c}")
        freq = (
            f"频率(Hz) 左臂:{self._count_left_pose} 右臂:{self._count_right_pose} "
            f"左夹爪:{self._count_left_clamp} 右夹爪:{self._count_right_clamp}"
        )
        print("\n[B 机收到] " + " | ".join(lines))
        print("[接收频率] " + freq)
        self._count_left_pose = 0
        self._count_right_pose = 0
        self._count_left_clamp = 0
        self._count_right_clamp = 0


def main(args=None):
    rclpy.init(args=args)
    node = CheckNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
