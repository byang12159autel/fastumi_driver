# Fastumi/ — bridge scripts and orchestrator

The TCP / ROS2 bridge between the in-container `xv_sdk` and host-side
consumers. No teleop application code lives here anymore.

## Files

| File | Side | Role |
|------|------|------|
| `fastumi_tcp_sender.py` | container (ROS1) | subscribes to `/xv_sdk/<UUID>/slam/pose` + `/clamp/Data`; ships newline-delimited JSON over TCP. |
| `fastumi_image_tcp_sender.py` | container (ROS1) | subscribes to fisheye L/R + color image topics; JPEG-encodes and ships length-prefixed binary frames over TCP. |
| `fastumi_tcp_receiver_ros2.py` | host (ROS2) | TCP server → publishes `/fastumi_teleop/{left,right}_pose` + `_clamp`. |
| `fastumi_image_tcp_receiver_ros2.py` | host (ROS2) | TCP server → publishes `/fastumi_teleop/.../compressed`. |
| `fastumi_xv_relay_ros2.py` | host (ROS2) | alternative pure-DDS relay (skips TCP) when both ends share a ROS2 graph. |
| `launch_fastumi_ros2.py` | host | orchestrator: container up, xv_sdk start, services, sender + receiver launch, foreground tear-down. |
| `check_fastumi_topics.py` | host | diagnostic — verifies `/fastumi_teleop/*` is publishing. |

## Run the ROS2 pipeline

```bash
source /opt/ros/humble/setup.bash
python3 launch_fastumi_ros2.py
```

Important env vars:

| Var | Default | Notes |
|-----|---------|-------|
| `FASTUMI_SERIAL_LEFT` | `250801DR48FP25002612` | tracker UUID for the left arm |
| `FASTUMI_SERIAL_RIGHT` | `250801DR48FP25002624` | empty string to skip second tracker |
| `FASTUMI_RECEIVER_IP` | `127.0.0.1` | host IP visible from the container |
| `FASTUMI_TCP_PORT` | `28999` | pose+clamp TCP port |
| `FASTUMI_IMAGE_TCP_PORT` | `28998` | image TCP port |
| `FASTUMI_SLAM_WAIT_S` | `12` | seconds between slam/start and color_camera/start |
| `FASTUMI_ENABLE_COLOR` | `1` | `0` skips color_camera/start |
| `FASTUMI_IMG_JPEG_QUALITY` | `60` | JPEG quality |
| `FASTUMI_IMG_MAX_FPS` | `30` | per-topic FPS cap |
| `FASTUMI_IMG_DOWNSCALE` | `1.0` | resize factor on the sender |

The launcher always restarts xv_sdk cleanly to avoid the "Time has to be
finite" assertion in the SDK that triggers when `slam/start` is called
on an already-running xv_sdk.

## Topics published on the host (ROS2)

```
/fastumi_teleop/{left,right}_pose                      geometry_msgs/PoseStamped
/fastumi_teleop/{left,right}_clamp                     std_msgs/Float64
/fastumi_teleop/{left,right}/fisheye/{l,r}/compressed  sensor_msgs/CompressedImage
/fastumi_teleop/{left,right}/color/compressed          sensor_msgs/CompressedImage
```

## Alternative: bypass ROS2 with robocam

If you want the data straight into Python without the ROS2 layer, the
[`robocam`](https://github.com/.../robocam) library has a `LumosCamera`
driver that vendors copies of these senders and acts as the TCP
receiver itself. See `robocam/drivers/lumos.py` and `lumos_stack.py`.

## Wire formats

**Pose+clamp (port 28999)** — newline-delimited JSON, ~100 Hz:

```json
{"left_pose":  {"position":[x,y,z], "orientation":[qx,qy,qz,qw]} | null,
 "right_pose": {...} | null,
 "left_clamp": float | null,
 "right_clamp": float | null}
```

**Images (port 28998)** — length-prefixed binary, big-endian:

```
[4 bytes : total_len]
[2 bytes : header_len]
[header_len bytes : utf-8 JSON header]
[total_len - 2 - header_len bytes : JPEG payload]

header = {"topic": "left/fisheye/l"|"left/fisheye/r"|"left/color"|"right/...",
          "stamp_ns": int, "w": int, "h": int}
```

## Troubleshooting

See [`../README_ben.md`](../README_ben.md) — covers udev / LIBUSB_ERROR_ACCESS,
the `Time has to be finite` xv_sdk crash, "topics exist but 0 Hz", and
re-creating the container after a reboot.
