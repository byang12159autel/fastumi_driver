#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
FastUMI xv_sdk ROS2 话题中继（替代原 TCP sender + receiver）

A机和B机均为 ROS2 且在同一网络下，直接用 DDS 通信，无需 TCP 桥接。
本节点运行在 A机（FastUMI 所在），订阅 xv_sdk 的 ROS2 话题，
转发为 /fastumi_teleop/* 标准话题，B机（R1Pro）通过 DDS 直接订阅。

订阅：
  /xv_sdk/SN{LEFT}/pose   (geometry_msgs/PoseStamped)
  /xv_sdk/SN{RIGHT}/pose  (geometry_msgs/PoseStamped)
  /xv_sdk/SN{LEFT}/clamp  (xv_ros2_msgs/Clamp)
  /xv_sdk/SN{RIGHT}/clamp (xv_ros2_msgs/Clamp)

发布：
  /fastumi_teleop/left_pose   (geometry_msgs/PoseStamped)
  /fastumi_teleop/right_pose  (geometry_msgs/PoseStamped)
  /fastumi_teleop/left_clamp  (std_msgs/Float64)
  /fastumi_teleop/right_clamp (std_msgs/Float64)

用法（在 A机上，ROS2 环境）：
  source /opt/ros/humble/setup.bash
  source ~/ros2_ws/install/setup.bash   # xv_ros2_msgs
  python3 fastumi_xv_relay_ros2.py

  可选环境变量：
    FASTUMI_DEBUG=1       调试打印（每秒一次）
"""
from __future__ import print_function

import os
import sys

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float64

try:
    from xv_ros2_msgs.msg import Clamp
except ImportError:
    print(
        "xv_ros2_msgs 未找到，请确保已 source xv_ros2_msgs 的工作空间:\n"
        "  source ~/ros2_ws/install/setup.bash",
        file=sys.stderr,
    )
    sys.exit(1)

# 设备序列号（与 fastumi_tcp_sender.py 一致，ROS2 下带 SN 前缀）
SERIAL_LEFT = "SN250801DR48FP25002692"
SERIAL_RIGHT = "SN250801DR48FP25002313"

DEBUG = os.environ.get("FASTUMI_DEBUG", "").lower() in ("1", "true", "yes")


class FastumiXvRelayNode(Node):
    def __init__(self):
        super().__init__("fastumi_xv_relay")

        # 发布者
        self._pub_left_pose = self.create_publisher(
            PoseStamped, "/fastumi_teleop/left_pose", 10
        )
        self._pub_right_pose = self.create_publisher(
            PoseStamped, "/fastumi_teleop/right_pose", 10
        )
        self._pub_left_clamp = self.create_publisher(
            Float64, "/fastumi_teleop/left_clamp", 10
        )
        self._pub_right_clamp = self.create_publisher(
            Float64, "/fastumi_teleop/right_clamp", 10
        )

        # 订阅 xv_sdk 话题
        left_pose_topic = "/xv_sdk/{}/pose".format(SERIAL_LEFT)
        right_pose_topic = "/xv_sdk/{}/pose".format(SERIAL_RIGHT)
        left_clamp_topic = "/xv_sdk/{}/clamp".format(SERIAL_LEFT)
        right_clamp_topic = "/xv_sdk/{}/clamp".format(SERIAL_RIGHT)

        self.create_subscription(PoseStamped, left_pose_topic, self._cb_left_pose, 10)
        self.create_subscription(PoseStamped, right_pose_topic, self._cb_right_pose, 10)
        self.create_subscription(Clamp, left_clamp_topic, self._cb_left_clamp, 10)
        self.create_subscription(Clamp, right_clamp_topic, self._cb_right_clamp, 10)

        # 调试
        self._last_log_time = 0.0
        self._left_pose_count = 0
        self._right_pose_count = 0
        self._left_clamp_count = 0
        self._right_clamp_count = 0

        if DEBUG:
            self._debug_timer = self.create_timer(1.0, self._debug_print)

        self.get_logger().info(
            "FastUMI xv_sdk 中继已启动（ROS2 DDS 直连模式）。\n"
            "  左手: {} → /fastumi_teleop/left_*\n"
            "  右手: {} → /fastumi_teleop/right_*".format(
                SERIAL_LEFT, SERIAL_RIGHT
            )
        )

    def _cb_left_pose(self, msg):
        self._pub_left_pose.publish(msg)
        self._left_pose_count += 1

    def _cb_right_pose(self, msg):
        self._pub_right_pose.publish(msg)
        self._right_pose_count += 1

    def _cb_left_clamp(self, msg):
        m = Float64()
        m.data = float(msg.data)
        self._pub_left_clamp.publish(m)
        self._left_clamp_count += 1

    def _cb_right_clamp(self, msg):
        m = Float64()
        m.data = float(msg.data)
        self._pub_right_clamp.publish(m)
        self._right_clamp_count += 1

    def _debug_print(self):
        self.get_logger().info(
            "频率(Hz) 左臂pose:{} 右臂pose:{} 左夹爪:{} 右夹爪:{}".format(
                self._left_pose_count,
                self._right_pose_count,
                self._left_clamp_count,
                self._right_clamp_count,
            )
        )
        self._left_pose_count = 0
        self._right_pose_count = 0
        self._left_clamp_count = 0
        self._right_clamp_count = 0


def main(args=None):
    rclpy.init(args=args)
    node = FastumiXvRelayNode()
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
