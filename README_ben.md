# Ben's notes

Stuff specific to this host that isn't in the upstream README. The goal:
read FastUMI Lumos pose / gripper / fisheye / RGB on ROS2 Humble.

---

## First-time setup (do once per machine)

### 1. Install XVisio udev rule on the host

Without this, the container hits `LIBUSB_ERROR_ACCESS (-3)` opening the
tracker. The container inherits the host's USB device permissions even
with `--privileged`.

```bash
sudo cp ~/Downloads/fastumi_driver/fastumi-docker/scripts/99-xvisio.rules \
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
cd ~/Downloads/fastumi_driver/fastumi-docker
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
python3 ~/Downloads/fastumi_driver/Fastumi/launch_fastumi_ros2.py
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

## Where things live

- `Fastumi/launch_fastumi_ros2.py` — host orchestrator (the entrypoint)
- `Fastumi/fastumi_tcp_sender.py` — pose+clamp ROS1→TCP (in container)
- `Fastumi/fastumi_image_tcp_sender.py` — fisheye+RGB JPEG ROS1→TCP (in container)
- `Fastumi/fastumi_tcp_receiver_ros2.py` — TCP→ROS2 PoseStamped+Float64 (host)
- `Fastumi/fastumi_image_tcp_receiver_ros2.py` — TCP→ROS2 CompressedImage (host)
- `fastumi-docker/scripts/99-xvisio.rules` — udev rule to copy to host
- `fastumi-docker/run.sh` — container build + start (patched to default `FASTUMI_SDK_DIR` to the in-repo SDK dir)
