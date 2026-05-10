#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Image TCP receiver (host, ROS2 Humble).

Receives JPEG frames from fastumi_image_tcp_sender.py running inside the
docker container and republishes each as sensor_msgs/CompressedImage on
  /fastumi_teleop/<side>/<cam>/compressed
where <side> in {left,right} and <cam> in {fisheye/l,fisheye/r,color}.

Env:
  FASTUMI_IMAGE_TCP_PORT   default 28998
  FASTUMI_DEBUG            print 1 Hz log of received topics if set
"""
from __future__ import print_function

import json
import os
import socket
import struct
import sys
import threading
import time

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage

DEFAULT_PORT = 28998
DEBUG = os.environ.get("FASTUMI_DEBUG", "").lower() in ("1", "true", "yes")


def _recv_exact(sock, n):
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            return None
        buf.extend(chunk)
    return bytes(buf)


class FastumiImageReceiverNode(Node):
    def __init__(self):
        super().__init__("fastumi_image_tcp_receiver")
        self._port = int(os.environ.get("FASTUMI_IMAGE_TCP_PORT", str(DEFAULT_PORT)))
        self._publishers_by_topic = {}
        self._lock = threading.Lock()
        self._counts = {}
        self._last_log = 0.0
        self._t = threading.Thread(target=self._run_server, daemon=True)
        self._t.start()
        self.get_logger().info("image receiver listening 0.0.0.0:{}".format(self._port))

    def _ensure_pub(self, out_topic):
        topic = "/fastumi_teleop/{}/compressed".format(out_topic)
        with self._lock:
            pub = self._publishers_by_topic.get(topic)
            if pub is None:
                pub = self.create_publisher(CompressedImage, topic, 5)
                self._publishers_by_topic[topic] = pub
                self.get_logger().info("publishing: {}".format(topic))
        return pub

    def _publish(self, header, jpeg_bytes):
        out_topic = header.get("topic")
        if not out_topic:
            return
        pub = self._ensure_pub(out_topic)
        msg = CompressedImage()
        stamp_ns = int(header.get("stamp_ns", 0))
        if stamp_ns <= 0:
            stamp_ns = self.get_clock().now().nanoseconds
        msg.header.stamp.sec = stamp_ns // 1_000_000_000
        msg.header.stamp.nanosec = stamp_ns % 1_000_000_000
        msg.header.frame_id = out_topic
        msg.format = "jpeg"
        msg.data = list(jpeg_bytes)
        pub.publish(msg)
        if DEBUG:
            self._counts[out_topic] = self._counts.get(out_topic, 0) + 1
            now = time.time()
            if now - self._last_log >= 1.0:
                self._last_log = now
                self.get_logger().info("[1s] " + ", ".join(
                    "{}={}".format(k, v) for k, v in self._counts.items()
                ))
                self._counts.clear()

    def _run_server(self):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("0.0.0.0", self._port))
        srv.listen(1)
        while rclpy.ok():
            try:
                sock, addr = srv.accept()
                self.get_logger().info("image sender connected: {}".format(addr))
                sock.settimeout(30.0)
                while rclpy.ok():
                    raw = _recv_exact(sock, 4)
                    if raw is None:
                        break
                    (total_len,) = struct.unpack(">I", raw)
                    payload = _recv_exact(sock, total_len)
                    if payload is None:
                        break
                    (hdr_len,) = struct.unpack(">H", payload[:2])
                    hdr_bytes = payload[2:2 + hdr_len]
                    jpeg = payload[2 + hdr_len:]
                    try:
                        header = json.loads(hdr_bytes.decode("utf-8"))
                    except Exception as e:
                        self.get_logger().warn("bad header: {}".format(e))
                        continue
                    self._publish(header, jpeg)
                try:
                    sock.close()
                except Exception:
                    pass
            except socket.timeout:
                continue
            except OSError as e:
                if rclpy.ok():
                    self.get_logger().warn("socket error: {}".format(e))
            except Exception as e:
                if rclpy.ok():
                    self.get_logger().warn("recv error: {}".format(e))
        try:
            srv.close()
        except Exception:
            pass


def main():
    rclpy.init()
    node = FastumiImageReceiverNode()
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


if __name__ == "__main__":
    sys.exit(main() or 0)
