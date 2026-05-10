#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
B 机（R1Pro 所在，仅 ROS2）：
  TCP 服务端，接收 A 机（FastUMI）发来的位姿与夹爪数据，发布到 ROS2 话题
  /fastumi_teleop/left_pose, right_pose, left_clamp, right_clamp，
  供 fastumi_r1pro_teleop_real.py 订阅。无需在 B 上运行 ROS1 或 ros1_bridge。

用法（在 B 机上，ROS2 环境）：
  export FASTUMI_TCP_PORT=28999   # 可选，默认 28999，需与 A 端一致
  export FASTUMI_DEBUG=1         # 可选，开启后每秒打印一次收到的位姿/夹爪，便于核对
  export FASTUMI_PUBLISH_HZ=100  # 可选，发布频率（Hz），默认 100，降低可减 CPU 占用
  source /opt/ros/<distro>/setup.bash
  python3 fastumi_tcp_receiver_ros2.py

先启动本节点，再在 A 机启动 fastumi_tcp_sender.py（A 会连到 B 的 IP:PORT）。
"""
from __future__ import print_function

import json
import os
import queue
import socket
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float64

DEFAULT_PORT = 28999
DEBUG = os.environ.get("FASTUMI_DEBUG", "").lower() in ("1", "true", "yes")
# 发布频率（Hz），过高会导致 CPU 占用高；100 Hz 对遥操作足够
DEFAULT_PUBLISH_HZ = 100
MAX_DRAIN_PER_CALL = 10  # 每次定时器回调最多从队列取几条再发布，避免单次回调过长


class FastumiTcpReceiverNode(Node):
    def __init__(self):
        super().__init__("fastumi_tcp_receiver")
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
        port = int(os.environ.get("FASTUMI_TCP_PORT", str(DEFAULT_PORT)))
        self._port = port
        self._sock = None
        self._last_log_time = 0.0
        self._log_interval = 1.0  # 调试时每隔多少秒打印一次
        self._state_queue = queue.Queue(maxsize=100)  # 子线程入队，主线程出队发布，避免跨线程 publish
        self._all_null_log_time = 0.0  # 用于节流（子线程用 time.time()）
        self._pending_all_null_warn = False
        publish_hz = float(os.environ.get("FASTUMI_PUBLISH_HZ", str(DEFAULT_PUBLISH_HZ)))
        publish_hz = max(10.0, min(500.0, publish_hz))
        timer_period = 1.0 / publish_hz
        self._thread = threading.Thread(target=self._run_server, daemon=True)
        self._thread.start()
        self._timer = self.create_timer(timer_period, self._drain_state_queue)
        self.get_logger().info(
            f"FastUMI TCP 接收端已启动，监听 0.0.0.0:{port}，发布 {publish_hz:.0f} Hz，等待 A 机连接。"
        )

    def _drain_state_queue(self):
        """在主线程中从队列取 state 并发布，保证 publish 在 spin 线程执行。单次最多取 MAX_DRAIN_PER_CALL 条以平滑 CPU。"""
        self._emit_all_null_warn_if_pending()
        n = 0
        try:
            while n < MAX_DRAIN_PER_CALL:
                state = self._state_queue.get_nowait()
                self._publish_state(state)
                n += 1
        except queue.Empty:
            pass

    def _publish_state(self, state):
        if DEBUG:
            now = self.get_clock().now().nanoseconds / 1e9
            if now - self._last_log_time >= self._log_interval:
                self._last_log_time = now
                self._log_received_state(state)
        stamp = self.get_clock().now().to_msg()
        if state.get("left_pose"):
            msg = PoseStamped()
            msg.header.stamp = stamp
            msg.header.frame_id = "fastumi"
            p = state["left_pose"].get("position", [0, 0, 0])
            o = state["left_pose"].get("orientation", [0, 0, 0, 1])
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = p[0], p[1], p[2]
            msg.pose.orientation.x, msg.pose.orientation.y = o[0], o[1]
            msg.pose.orientation.z, msg.pose.orientation.w = o[2], o[3]
            self._pub_left_pose.publish(msg)
        if state.get("right_pose"):
            msg = PoseStamped()
            msg.header.stamp = stamp
            msg.header.frame_id = "fastumi"
            p = state["right_pose"].get("position", [0, 0, 0])
            o = state["right_pose"].get("orientation", [0, 0, 0, 1])
            msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = p[0], p[1], p[2]
            msg.pose.orientation.x, msg.pose.orientation.y = o[0], o[1]
            msg.pose.orientation.z, msg.pose.orientation.w = o[2], o[3]
            self._pub_right_pose.publish(msg)
        if state.get("left_clamp") is not None:
            m = Float64()
            m.data = float(state["left_clamp"])
            self._pub_left_clamp.publish(m)
        if state.get("right_clamp") is not None:
            m = Float64()
            m.data = float(state["right_clamp"])
            self._pub_right_clamp.publish(m)

    def _log_all_null_throttled(self):
        """收到的一帧全为空时，节流打印提示（避免刷屏）。在子线程中调用，用 time.time()。"""
        now = time.time()
        if now - self._all_null_log_time >= 5.0:
            self._all_null_log_time = now
            # 子线程中仅做节流判断，实际日志由主线程打印（见下方 create_timer 回调）
            self._pending_all_null_warn = True

    def _emit_all_null_warn_if_pending(self):
        """主线程定时器中调用：若子线程标记了「全空」警告，则打印一次并清除。"""
        if getattr(self, "_pending_all_null_warn", False):
            self._pending_all_null_warn = False
            self.get_logger().warn(
                "收到数据但本帧全为空（left/right_pose、clamp 均为 null）。"
                "请确认 A 机 xv_sdk 的位姿与夹爪话题是否在发布。"
            )

    def _log_received_state(self, state):
        """调试用：打印当前收到的一帧数据，便于与 A 机对比。"""
        parts = []
        if state.get("left_pose"):
            p = state["left_pose"].get("position", [0, 0, 0])
            o = state["left_pose"].get("orientation", [0, 0, 0, 1])
            parts.append(f"左臂 pose: pos=[{p[0]:.3f},{p[1]:.3f},{p[2]:.3f}] quat=[{o[0]:.3f},{o[1]:.3f},{o[2]:.3f},{o[3]:.3f}]")
        if state.get("right_pose"):
            p = state["right_pose"].get("position", [0, 0, 0])
            o = state["right_pose"].get("orientation", [0, 0, 0, 1])
            parts.append(f"右臂 pose: pos=[{p[0]:.3f},{p[1]:.3f},{p[2]:.3f}] quat=[{o[0]:.3f},{o[1]:.3f},{o[2]:.3f},{o[3]:.3f}]")
        if state.get("left_clamp") is not None:
            parts.append(f"左夹爪: {state['left_clamp']:.3f}")
        if state.get("right_clamp") is not None:
            parts.append(f"右夹爪: {state['right_clamp']:.3f}")
        if parts:
            self.get_logger().info("[B机收到] " + " | ".join(parts))

    def _run_server(self):
        server = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        server.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        server.bind(("0.0.0.0", self._port))
        server.listen(1)
        buf = b""
        while rclpy.ok():
            try:
                self._sock, addr = server.accept()
                self.get_logger().info(f"A 机已连接: {addr}")
                buf = b""
                self._sock.settimeout(30.0)
                while rclpy.ok():
                    data = self._sock.recv(4096)
                    if not data:
                        break
                    buf += data
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        try:
                            state = json.loads(line.decode("utf-8"))
                            has_any = (
                                state.get("left_pose") or state.get("right_pose")
                                or state.get("left_clamp") is not None
                                or state.get("right_clamp") is not None
                            )
                            if not has_any:
                                self._log_all_null_throttled()
                            try:
                                self._state_queue.put_nowait(state)
                            except queue.Full:
                                time.sleep(0)  # 丢帧时让出 CPU，减轻负载
                        except (json.JSONDecodeError, TypeError) as e:
                            self.get_logger().warn(f"解析 JSON 失败: {e}")
                self._sock.close()
            except socket.timeout:
                continue
            except OSError as e:
                if rclpy.ok():
                    self.get_logger().warn(f"连接异常: {e}")
            except Exception as e:
                if rclpy.ok():
                    self.get_logger().warn(f"接收异常: {e}")
        try:
            server.close()
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = FastumiTcpReceiverNode()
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
