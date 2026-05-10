# fastumi_driver — FastUMI Lumos hardware bridge

The hardware-side stack for the XVisio FastUMI Pro Lumos handheld tracker:
docker container + ROS1 `xv_sdk` driver + small TCP senders that ship pose
and camera frames to whichever process is listening on the host.

This repo no longer contains the R1Pro teleop application code — that has
been removed. What remains is the bridge layer + the system dependencies
(docker image, vendor SDK).

## Repository layout

```
.
├── Fastumi/                 In-container TCP senders + host-side ROS2 receivers
│   ├── fastumi_tcp_sender.py            ROS1 → newline-JSON over TCP (pose+clamp)
│   ├── fastumi_image_tcp_sender.py      ROS1 → JPEG over TCP (fisheye+RGB)
│   ├── fastumi_tcp_receiver_ros2.py     TCP → /fastumi_teleop/{left,right}_*
│   ├── fastumi_image_tcp_receiver_ros2.py  TCP → CompressedImage
│   ├── fastumi_xv_relay_ros2.py         alternative DDS-only relay (no TCP hop)
│   ├── launch_fastumi_ros2.py           orchestrator: docker + xv_sdk + senders + receivers
│   └── check_fastumi_topics.py          diagnostic
│
├── fastumi-docker/          Reproducible ROS Noetic container that hosts xv_sdk.
│   ├── Dockerfile, run.sh
│   ├── scripts/             entrypoint, setup_lumos, udev rules
│   └── workspace/src/       catkin sources for xv_sdk + fastumi_viz
│
├── FastUMI_Hardware_SDK/    Vendor SDK snapshot — XVSDK_focal_amd64.deb
│                            installers consumed by `sudo setup_lumos`
│
├── README.md                this file
└── README_ben.md            host-specific setup notes (udev, UUIDs, troubleshooting)
```

## Two ways to consume the bridge

### A) ROS2 topics on the host
Run the orchestrator. It brings up the container, starts xv_sdk + senders,
runs host-side ROS2 receivers, and you read everything as standard ROS2
topics under `/fastumi_teleop/...`.

```bash
source /opt/ros/humble/setup.bash
python3 Fastumi/launch_fastumi_ros2.py
```

See [`README_ben.md`](README_ben.md) for environment variables and
first-time setup (udev rule, container build, `setup_lumos`).

### B) Direct TCP from a Python program (via robocam)
The [`robocam`](https://github.com/.../robocam) library has a
`LumosCamera` driver that vendors copies of the two senders and acts as
the TCP receiver itself. No ROS2 needed.

```bash
# stack up (replaces launch_fastumi_ros2.py for this path)
python -m robocam.drivers.lumos_stack up
```

```python
from robocam.drivers.lumos import LumosCamera
cam = LumosCamera(side="left", enable_color=True)
data = cam.read()  # CameraData with fisheye_left, fisheye_right, rgb, pose, clamp
```

## Architecture

```
[Lumos tracker @ USB3]
        │ 30 Hz fisheye + 200 Hz IMU + 200 Hz clamp
        ▼
[xv_sdk @ ROS1 Noetic in fastumi container]   ← SLAM converges (conf=1.0)
        │ /xv_sdk/<UUID>/{slam/pose,clamp/Data,fisheye_cameras/...,color_camera/image}
        ▼
[fastumi_tcp_sender + fastumi_image_tcp_sender @ container]
        │ TCP (loopback)
        ▼
   ┌─────────────────────┴─────────────────────┐
   ▼                                           ▼
[fastumi_*_receiver_ros2.py @ host]        [LumosCamera @ robocam]
   │                                           │
   ▼                                           ▼
ROS2 topics /fastumi_teleop/*           CameraData.images / .other_sensors
```

## First-time setup

See [`README_ben.md`](README_ben.md) for the canonical step-by-step:
udev rule install, `./run.sh` to build the docker image, `sudo setup_lumos`
inside the container to install the XVSDK `.deb`.

## Hardware notes

- Tracker UUID is the device serial — read it via
  `cat /sys/bus/usb/devices/*/serial` (XVisio vendor id is `040e`).
- USB: bump `usbcore.usbfs_memory_mb=128` via grub for multi-tracker
  setups (default 16 MB starves multiple Lumos units).
- SLAM needs visual-inertial bootstrap → physically wiggle the tracker
  for ~10 s after starting xv_sdk until pose flows at ~500 Hz.
- Running `color_camera` concurrent with SLAM can starve the fisheye
  feed over USB3 — fine for one tracker, marginal for two.

## Credits

- `FastUMI_Hardware_SDK/` — vendored snapshot of
  https://github.com/FastUMIData/FastUMI_Hardware_SDK
- XVisio XVSDK — © XVisio Technology, see `FastUMI_Hardware_SDK/xv/`.
