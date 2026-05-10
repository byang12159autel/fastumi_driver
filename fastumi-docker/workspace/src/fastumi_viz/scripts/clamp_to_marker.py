#!/usr/bin/env python3
"""Render the FastUMI Pro Lumos gripper trigger as live RViz markers.

The XVSDK driver publishes the trigger squeeze as a single scalar on
``/xv_sdk/<uuid>/clamp/Data`` (xv_sdk/Clamp, field ``data``). That number
is hard to eyeball on its own, so this node maps it to something you
can actually see:

  1. Two parallel-jaw cube markers attached to ``tcp_link``. They slide
     apart when the trigger is released and slide together when you
     squeeze, giving a visual "open / close" readout in the 3D view.
  2. A ``std_msgs/Float32`` on ``~value_norm`` (0 = open, 1 = closed)
     that you can throw into rqt_plot for a time-series view.
  3. A ``visualization_msgs/Marker`` text label that shows the raw and
     normalised value next to the gripper.

Params (private):
  ~clamp_topic    (str)   default /xv_sdk/<uuid>/clamp/Data
  ~tcp_frame      (str)   default tcp_link        - markers attach here
  ~marker_topic   (str)   default /gripper/markers
  ~value_topic    (str)   default /gripper/value
  ~data_min       (float) default 0.0   raw value at one extreme
  ~data_max       (float) default 1.0   raw value at the other extreme
  ~invert         (bool)  default True  flip the squeeze direction so
                                         physically closing the trigger
                                         closes the jaws in RViz
  ~jaw_length     (float) default 0.04  metres, cube size along TCP +z
  ~jaw_width      (float) default 0.01  metres, cube size along TCP y
  ~jaw_thickness  (float) default 0.01  metres, cube size along TCP x
  ~max_opening    (float) default 0.08  metres, full separation at 0
  ~min_opening    (float) default 0.00  metres, separation when squeezed
  ~publish_rate   (float) default 30.0  Hz (markers re-published even
                                          if the driver stalls)
"""
import threading

import rospy
from std_msgs.msg import ColorRGBA, Float32
from geometry_msgs.msg import Point, Vector3
from visualization_msgs.msg import Marker, MarkerArray

try:
    from xv_sdk.msg import Clamp
except ImportError as exc:
    raise SystemExit(
        "xv_sdk/Clamp.msg not on PYTHONPATH - did you source "
        "/workspace/devel/setup.bash?"
    ) from exc


class ClampVisualiser:
    def __init__(self) -> None:
        self.tcp_frame = rospy.get_param("~tcp_frame", "tcp_link")
        self.clamp_topic = rospy.get_param(
            "~clamp_topic", "/xv_sdk/clamp/Data"
        )
        marker_topic = rospy.get_param("~marker_topic", "/gripper/markers")
        value_topic = rospy.get_param("~value_topic", "/gripper/value")

        self.data_min = float(rospy.get_param("~data_min", 0.0))
        self.data_max = float(rospy.get_param("~data_max", 1.0))
        if self.data_max <= self.data_min:
            rospy.logwarn(
                "[clamp_to_marker] data_max (%.3f) <= data_min (%.3f); "
                "falling back to [0,1]", self.data_max, self.data_min,
            )
            self.data_min, self.data_max = 0.0, 1.0

        self.invert = bool(rospy.get_param("~invert", True))
        self.jaw_length = float(rospy.get_param("~jaw_length", 0.04))
        self.jaw_width = float(rospy.get_param("~jaw_width", 0.01))
        self.jaw_thickness = float(rospy.get_param("~jaw_thickness", 0.01))
        self.max_opening = float(rospy.get_param("~max_opening", 0.08))
        self.min_opening = float(rospy.get_param("~min_opening", 0.0))
        self.rate_hz = float(rospy.get_param("~publish_rate", 30.0))

        self._lock = threading.Lock()
        self._last_raw = 0.0
        self._last_norm = 0.0
        self._stamp = rospy.Time.now()
        self._got_data = False

        self.pub_markers = rospy.Publisher(
            marker_topic, MarkerArray, queue_size=2, latch=True
        )
        self.pub_value = rospy.Publisher(
            value_topic, Float32, queue_size=10
        )
        self.sub = rospy.Subscriber(
            self.clamp_topic, Clamp, self._on_clamp, queue_size=50
        )

        rospy.loginfo(
            "[clamp_to_marker] %s -> markers on %s, value on %s, "
            "attached to '%s', data range [%.3f, %.3f] -> opening "
            "[%.3f, %.3f] m",
            self.clamp_topic, marker_topic, value_topic, self.tcp_frame,
            self.data_min, self.data_max,
            self.max_opening, self.min_opening,
        )

    def _on_clamp(self, msg: Clamp) -> None:
        raw = float(msg.data)
        span = self.data_max - self.data_min
        norm = (raw - self.data_min) / span
        norm = max(0.0, min(1.0, norm))
        if self.invert:
            norm = 1.0 - norm
        with self._lock:
            self._last_raw = raw
            self._last_norm = norm
            self._stamp = msg.header.stamp if msg.header.stamp.to_sec() > 0 \
                else rospy.Time.now()
            self._got_data = True
        self.pub_value.publish(Float32(data=norm))

    def _make_jaw(self, marker_id: int, y_offset: float, color: ColorRGBA,
                   stamp: rospy.Time) -> Marker:
        m = Marker()
        m.header.frame_id = self.tcp_frame
        m.header.stamp = stamp
        m.ns = "gripper_jaws"
        m.id = marker_id
        m.type = Marker.CUBE
        m.action = Marker.ADD
        m.pose.position = Point(x=0.0, y=y_offset, z=self.jaw_length * 0.5)
        m.pose.orientation.w = 1.0
        m.scale = Vector3(
            x=self.jaw_thickness,
            y=self.jaw_width,
            z=self.jaw_length,
        )
        m.color = color
        m.lifetime = rospy.Duration(0)
        m.frame_locked = True
        return m

    def _make_label(self, raw: float, norm: float,
                    stamp: rospy.Time) -> Marker:
        m = Marker()
        m.header.frame_id = self.tcp_frame
        m.header.stamp = stamp
        m.ns = "gripper_label"
        m.id = 10
        m.type = Marker.TEXT_VIEW_FACING
        m.action = Marker.ADD
        m.pose.position = Point(x=0.0, y=0.0, z=self.jaw_length + 0.02)
        m.pose.orientation.w = 1.0
        m.scale.z = 0.015
        m.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=0.9)
        state = "NO DATA" if not self._got_data else (
            f"grip {norm * 100:5.1f}%  (raw {raw:+.3f})"
        )
        m.text = state
        m.lifetime = rospy.Duration(0)
        m.frame_locked = True
        return m

    def _publish(self, _event) -> None:
        with self._lock:
            raw = self._last_raw
            norm = self._last_norm
            got = self._got_data
            stamp = self._stamp

        if stamp.to_sec() <= 0.0:
            stamp = rospy.Time.now()

        opening = self.max_opening + norm * (
            self.min_opening - self.max_opening
        )
        half = opening * 0.5

        green = 1.0 - norm
        red = norm
        jaw_color = ColorRGBA(r=red, g=green, b=0.2, a=0.9) if got \
            else ColorRGBA(r=0.4, g=0.4, b=0.4, a=0.6)

        arr = MarkerArray()
        arr.markers.append(self._make_jaw(0, +half, jaw_color, stamp))
        arr.markers.append(self._make_jaw(1, -half, jaw_color, stamp))
        arr.markers.append(self._make_label(raw, norm, stamp))
        self.pub_markers.publish(arr)

    def spin(self) -> None:
        period = 1.0 / max(self.rate_hz, 1.0)
        rospy.Timer(rospy.Duration(period), self._publish)
        rospy.spin()


def main() -> None:
    rospy.init_node("clamp_to_marker")
    ClampVisualiser().spin()


if __name__ == "__main__":
    main()
