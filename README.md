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
│   ├── Dockerfile, run.sh   run.sh is patched to default `FASTUMI_SDK_DIR` to the in-repo SDK dir
│   ├── scripts/             entrypoint, setup_lumos, udev rules (99-xvisio.rules)
│   └── workspace/src/       catkin sources for xv_sdk + fastumi_viz
│
├── FastUMI_Hardware_SDK/    Vendor SDK snapshot — XVSDK_focal_amd64.deb
│                            installers consumed by `sudo setup_lumos`
│
└── README.md                this file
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

---

## First-time setup (do once per machine)

The commands below assume `$FASTUMI_DRIVER` points at wherever you cloned
this repo. Set it once per shell (or add to `~/.bashrc`):

```bash
export FASTUMI_DRIVER=/path/to/fastumi_driver   # e.g. ~/fastumi_driver, ~/Downloads/fastumi_driver, ...
cd "$FASTUMI_DRIVER" && git submodule update --init --recursive
```

### 1. Install XVisio udev rule on the host

Without this, the container hits `LIBUSB_ERROR_ACCESS (-3)` opening the
tracker. The container inherits the host's USB device permissions even
with `--privileged`.

```bash
sudo cp "$FASTUMI_DRIVER/fastumi-docker/scripts/99-xvisio.rules" \
        /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
```

Unplug + replug the tracker. Verify:

```bash
lsusb | grep 040e          # Bus 003 Device <NN>: ID 040e:f408 MCCI XVisio vSLAM
ls -l /dev/bus/usb/003/<NN>   # group plugdev / video / 666, NOT root-only
```

### 2. Build the docker container

```bash
cd "$FASTUMI_DRIVER/fastumi-docker"
./run.sh
```

The first run builds the image (5-10 min) and drops you into a container
shell. The auto `catkin_make` will fail with `xvsdk not provided` —
that's expected, the SDK .deb isn't installed yet.

### 3. Install the XVSDK inside the container

In the container shell (`fastumi@fastumi:/workspace$`):

```bash
sudo setup_lumos
```

This installs the `XVSDK_focal_amd64.deb` and runs `catkin_make` with
the right flags. When done you'll have `/workspace/devel/setup.bash`
and `roslaunch xv_sdk xv_sdk.launch` will work.

You can `exit` the container shell — the container itself keeps running
detached.

---

## Every run

### 1. (If udev rule isn't installed) chmod the device

Skip this if you did the permanent udev fix above.

```bash
for d in $(lsusb | awk '/040e:/ {gsub(":",""); print "/dev/bus/usb/"$2"/"$4}'); do
    sudo chmod 666 "$d"
done
```

### 2. Find the connected tracker UUID(s)

```bash
docker exec fastumi bash -c 'for d in /sys/bus/usb/devices/*; do
  [ -f "$d/idVendor" ] && [ "$(cat $d/idVendor)" = "040e" ] && \
    echo "UUID: $(cat $d/serial 2>/dev/null)"
done'
# UUID: 250801DR48FP25002333
```

### 3. Launch everything

```bash
export FASTUMI_SERIAL_LEFT=250801DR48FP25002333   # the UUID from step 2
export FASTUMI_SERIAL_RIGHT=                       # empty if only one tracker
source /opt/ros/humble/setup.bash
python3 "$FASTUMI_DRIVER/Fastumi/launch_fastumi_ros2.py"
```

What it does:
1. Always kills any existing xv_sdk + senders (clean state — required
   to avoid the "Time has to be finite" SDK crash).
2. `roslaunch xv_sdk xv_sdk.launch` inside the container, detached.
3. Calls `slam/start` and `clamp/start` for each UUID.
4. Waits 12 s — **wiggle the tracker (figure-8) during this window** so
   visual-inertial SLAM converges.
5. Calls `color_camera/start`.
6. Pushes the in-container TCP senders (pose+clamp on 28999, images
   on 28998) and starts the host-side ROS2 receivers.
7. Foreground; Ctrl-C to tear it all down.

### 4. Verify

In another terminal:

```bash
source /opt/ros/humble/setup.bash
ros2 topic list | grep fastumi_teleop
ros2 topic hz /fastumi_teleop/left_pose                   # ~100 Hz
ros2 topic hz /fastumi_teleop/left/fisheye/l/compressed   # ~12 Hz (USB-bound)
ros2 topic echo /fastumi_teleop/left_pose --once          # see real numbers
```

View images:
```bash
ros2 run rqt_image_view rqt_image_view /fastumi_teleop/left/fisheye/l/compressed
```

---

## Topics produced

| Topic | Type | Rate |
|---|---|---|
| `/fastumi_teleop/{left,right}_pose` | `geometry_msgs/PoseStamped` | ~100 Hz |
| `/fastumi_teleop/{left,right}_clamp` | `std_msgs/Float64` | ~100 Hz |
| `/fastumi_teleop/{left,right}/fisheye/{l,r}/compressed` | `sensor_msgs/CompressedImage` | ~12 Hz |
| `/fastumi_teleop/{left,right}/color/compressed` | `sensor_msgs/CompressedImage` | ~12 Hz |

`right_*` topics exist as publishers even when `FASTUMI_SERIAL_RIGHT` is
empty — they just stay silent. Don't subscribe to them downstream.

Tune image rate / size with env vars before launching:
- `FASTUMI_IMG_JPEG_QUALITY` (default 60)
- `FASTUMI_IMG_MAX_FPS` (default 30, but USB starves it to ~12)
- `FASTUMI_IMG_DOWNSCALE` (default 1.0)
- `FASTUMI_ENABLE_COLOR=0` to skip RGB if it's destabilising fisheye/SLAM

## Hardware notes

- Tracker UUID is the device serial — read it via
  `cat /sys/bus/usb/devices/*/serial` (XVisio vendor id is `040e`).
- USB: bump `usbcore.usbfs_memory_mb=128` via grub for multi-tracker
  setups (default 16 MB starves multiple Lumos units).
- USB 2.0 is enough to stream all the cameras (fisheye + RGB), but SLAM
  is only stable on USB 3.0 — on a 2.0 link the IMU/fisheye bandwidth
  starves and pose updates stutter or diverge. Use a USB 3.0 port + a
  USB 3.0-rated cable for any run where you care about tracking.
- SLAM needs visual-inertial bootstrap → physically wiggle the tracker
  for ~10 s after starting xv_sdk until pose flows at ~500 Hz.
- Running `color_camera` concurrent with SLAM can starve the fisheye
  feed over USB3 — fine for one tracker, marginal for two.

---

## Troubleshooting

### Logs

```bash
docker exec fastumi tail -f /tmp/xv_sdk.log        # SDK / SLAM
docker exec fastumi tail -f /tmp/tcp_sender.log    # pose+clamp bridge
docker exec fastumi tail -f /tmp/img_sender.log    # image bridge
```

### `LIBUSB_ERROR_ACCESS (-3)` in `xv_sdk.log`

Permissions. Either install the udev rule (first-time setup §1) or
chmod the current device node (every-run §1).

### `xv_sdk.log` ends with `Time has to be finite`

```
Last FE<4,32> host time stamp X is greater than this frame Y
terminate called after throwing an instance of 'std::runtime_error'
  what(): Time has to be finite.
```

Triggered by calling `slam/start` on an xv_sdk that already has SLAM
running (stale fisheye frame collides with new callback). The launcher
now always restarts xv_sdk clean to avoid this. **Don't run a manual
`roslaunch xv_sdk xv_sdk.launch` and the orchestrator at the same
time.** If you hit it anyway:

```bash
docker exec fastumi bash -c 'pkill -9 -f xv_sdk_node; pkill -9 -f roslaunch; pkill -9 -f roscore'
sleep 2
# rerun the launcher
```

### Topics exist but `ros2 topic hz` reports 0 Hz

Two layers to check:

```bash
# inside container — confirms data leaves xv_sdk
docker exec fastumi bash -lc 'source /opt/ros/noetic/setup.bash && source /workspace/devel/setup.bash && timeout 3 rostopic hz /xv_sdk/<UUID>/slam/pose'
```

- ROS1 silent → SLAM hasn't converged. Wiggle harder.
- ROS1 flowing but ROS2 silent → in-container TCP sender died or has
  stale subscriptions. Easiest fix: Ctrl-C the launcher and rerun (it
  restarts everything cleanly).

### Container is gone (`docker rm`'d or system rebooted)

Just rerun `./run.sh` from `fastumi-docker/`. Image is already built;
this just creates the container. Then run `sudo setup_lumos` again
inside if `/workspace/devel/setup.bash` is missing.

---

## Credits

- `FastUMI_Hardware_SDK/` — vendored snapshot of
  https://github.com/FastUMIData/FastUMI_Hardware_SDK
- XVisio XVSDK — © XVisio Technology, see `FastUMI_Hardware_SDK/xv/`.
