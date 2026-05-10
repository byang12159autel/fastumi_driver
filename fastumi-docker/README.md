# fastumi-docker

A reproducible Docker environment for running [**Fast-UMI**](https://github.com/YdingTeam/FastUMI_Data) — the handheld Universal Manipulation Interface that uses an Intel RealSense **T265** tracker + a **GoPro** (or any USB camera) for robot-learning data collection.

The image bundles exactly the versions FastUMI recommends:

| Component        | Version                                               |
| ---------------- | ----------------------------------------------------- |
| Base OS          | Ubuntu 20.04                                          |
| ROS              | Noetic (desktop-full)                                 |
| librealsense     | **v2.53.1** (last release with T265 support)          |
| realsense2_camera| **2.3.2**                                             |
| Python           | 3.8                                                   |
| usb_cam          | from `ros-noetic-usb-cam`                             |

Your catkin workspace at `./workspace` is bind-mounted into the container at `/workspace`, so packages and data persist across runs.

---

## 1. Prerequisites (host)

- Linux with Docker ≥ 20.10
- `docker compose` plugin (for the compose path) — optional
- For RViz / GUI: an X server (the usual case on a Linux desktop)
- For the RealSense T265 and GoPro: plug them into USB **before** starting the container (they will hot-plug too thanks to `/dev:/dev`)
- (Optional) NVIDIA GPU + `nvidia-container-toolkit` if you want hardware-accelerated RViz

Allow containers to talk to your X server once per login session:

```bash
xhost +local:root
```

## 2. Build and start the container

Two equivalent options — pick one.

### Option A — one-liner helper

```bash
./run.sh
```

First invocation builds the image (~15 min, downloads + compiles librealsense). Subsequent calls reuse the image and re-enter the same container.

### Option B — docker compose

```bash
docker compose build
docker compose up -d
docker compose exec fastumi bash
```

You should land inside the container at `/workspace` with ROS + RealSense overlays already sourced.

## 3. First-time FastUMI setup (inside the container)

```bash
bash /workspace/../scripts/setup_fastumi.sh   # if you copied the script in
# or, more simply, from the host:
docker compose exec fastumi bash -lc "cd /workspace/src \
    && git clone https://github.com/YdingTeam/FastUMI_Data.git \
    && pip install --user -r FastUMI_Data/requirements.txt \
    && cd /workspace && catkin_make"
```

This clones `FastUMI_Data` into `workspace/src/` (visible on the host) and builds the catkin workspace.

## 4. Typical workflow

Open one terminal per step (`docker compose exec fastumi bash` each time) or use `tmux` inside the container.

```bash
# Terminal 1 — ROS master
roscore

# Terminal 2 — RealSense T265
roslaunch realsense2_camera rs_t265.launch

# Terminal 3 — GoPro / USB camera
roslaunch usb_cam usb_cam-test.launch

# Terminal 4 — RViz
rviz
#   add an Odometry display on /camera/odom/sample
#   add an Image display on /usb_cam/image_raw

# Terminal 5 — data collection
cd /workspace/src/FastUMI_Data
# edit the save path inside data_collection.py first
python3 data_collection.py
```

## 5. FastUMI **Pro Lumos** (XVisio tracker)

If you're on the **Pro Lumos** hardware (the newer XVisio-based handheld) you don't use the RealSense T265 — you install Lumos's **XVSDK** and use the `xv_sdk` ROS1 wrapper that ships with [`FastUMI_Hardware_SDK`](https://github.com/FastUMIRobotics/FastUMI_Hardware_SDK).

This Docker is already set up for that. The default compose mount is:

| Host                                                 | In container         |
| ---------------------------------------------------- | -------------------- |
| `~/Documents/FastUMI_Hardware_SDK`                   | `/opt/fastumi_sdk`   |

Override with `FASTUMI_SDK_DIR=...` if your clone lives elsewhere:

```bash
FASTUMI_SDK_DIR=/path/to/FastUMI_Hardware_SDK ./run.sh
# or
FASTUMI_SDK_DIR=/path/to/FastUMI_Hardware_SDK docker compose up -d
```

### Option A — bake the SDK into the image (recommended)

Drop the `.deb` into `vendor/` *before* the first `docker build`:

```bash
cp ~/Documents/FastUMI_Hardware_SDK/xv/sdk/20260312/XVSDK_focal_amd64.deb vendor/
./run.sh        # builds image with xvsdk pre-installed
```

The `Dockerfile` auto-detects any `vendor/XVSDK_*amd64*.deb` and runs `dpkg -i` during the build. The xvisio udev rule (VID `040e`) is also installed.

### Option B — install at runtime (no image rebuild)

If you didn't put a `.deb` in `vendor/`:

```bash
./run.sh                                   # enter container
sudo /opt/fastumi_sdk/../scripts/setup_lumos.sh           # latest release in /opt/fastumi_sdk/xv/sdk/*
sudo /opt/fastumi_sdk/../scripts/setup_lumos.sh 20260312  # pick a specific release
```

`setup_lumos.sh` does what `xv/scripts/install-ros1.sh` does, but inside our container and into `/workspace`:

1. Copies `99-xvisio.rules` to `/etc/udev/rules.d/`.
2. `dpkg -i` the chosen `XVSDK_focal_amd64*.deb`.
3. `rsync`s `/usr/share/ros-wrapper/xv_sdk` into `/workspace/src/xv_sdk`.
4. `catkin_make` in `/workspace` with `XVSDK_INCLUDE_DIRS` / `XVSDK_LIBRARIES` pointed at the system install.

### Run the Lumos driver + live RViz

```bash
source /workspace/devel/setup.bash

# raw driver
roslaunch xv_sdk xv_sdk.launch

# OR: driver + pose-to-TF bridge + RViz (trajectory + TCP + camera)
roslaunch fastumi_viz lumos_viz.launch
```

The `lumos.rviz` config shows: the moving **`lumos_frame`** axes (live tracker pose), the **`tcp_link`** axes (gripper tip, 10 cm off the tracker along +Z by default), a cyan **trajectory** line accumulated in `250801DR48FP25002612/map_optical_frame`, and the Lumos's own **color camera** image at 60 Hz.

The XVSDK 3.x driver publishes:

| Data | Topic | Rate |
|---|---|---|
| Pose (with confidence) | `/xv_sdk/<uuid>/slam/pose` (`xv_sdk/PoseStampedConfidence`) | 500 Hz |
| Trajectory | `/xv_sdk/<uuid>/slam/trajectory` (`nav_msgs/Path`) | 10 Hz |
| Color camera | `/xv_sdk/<uuid>/color_camera/image` | 60 Hz |
| Fisheye L/R | `/xv_sdk/<uuid>/fisheye_cameras/{left,right}/image` | ~5 Hz (ROS downsampled; SLAM uses raw stream internally) |
| IMU | `/xv_sdk/<uuid>/imu_sensor/data_raw` | 500 Hz |

where `<uuid>` is the Lumos's full USB serial number (e.g. `250801DR48FP25002612`). `/slam/pose` is bridged into the TF tree as `map_optical_frame -> lumos_frame` by `pose_to_tf.py`, so RViz sees a moving frame.

### Switching to a different Lumos (new serial)

The serial is hardcoded in three files (`xv_sdk/config/default.yaml`, `lumos_viz.launch`, `lumos.rviz`). Rather than editing them by hand, run the helper either **on the host** (before launching the container) or **inside the container**:

```bash
# Auto-detect from the plugged-in tracker (requires the Lumos to be connected)
./scripts/configure_lumos.sh
# …or pass the serial explicitly
./scripts/configure_lumos.sh 250801DR48FP25009999
```

Inside the container it's on `$PATH` as `configure_lumos`:

```bash
configure_lumos                         # auto-detect
configure_lumos 250801DR48FP25009999    # explicit
```

The script rewrites the three files in-place, prints before/after, then tells you what to re-run. After it finishes:

```bash
docker exec fastumi bash -lc 'cd /workspace && source /opt/ros/noetic/setup.bash && catkin_make'
# kill any prior launch, then
roslaunch fastumi_viz lumos_viz.launch
```

If you want to keep the driver defaults generic and only override for one session, every relevant path is exposed as a launch arg:

```bash
roslaunch fastumi_viz lumos_viz.launch \
    device_uuid:=250801DR48FP25009999 \
    tcp_frame:=gripper_tcp
```

Note: overriding `device_uuid` on the command line changes what topics the driver listens to and what TF frame `pose_to_tf` emits, but the RViz config has the topic strings baked in, so the Path/Image displays will still point at the old serial until you run `configure_lumos`.

### USB bandwidth (multi-device setups)

`xv/scripts/multi-support.sh` adds `usbcore.usbfs_memory_mb=128` to grub and reboots — this **must be done on the host**, not inside the container (containers can't change kernel boot params). Run it once on the host before launching the container if you'll have multiple Lumos devices on the same USB tree.

### Troubleshooting Lumos

```bash
# is the tracker enumerated on the USB bus?
lsusb | grep 040e        # XVisio VID

# does the xvsdk runtime see it?
xv_sdk_node              # should print device(s) found

# common fix: missing /etc/udev/rules.d/99-xvisio.rules on the host
sudo cp /opt/fastumi_sdk/xv/scripts/99-xvisio.rules /etc/udev/rules.d/   # on host
sudo udevadm control --reload-rules && sudo udevadm trigger              # on host
```

---

## 6. Live visualization (`fastumi_viz`)

You'll usually want to **see** what the operator is doing while data is being collected — the trajectory of the gripper in 3D and the live camera feed — instead of only inspecting CSV/HDF5 afterwards.

The `workspace/src/fastumi_viz/` package shipped with this repo gives you that with one command:

```bash
# inside the container, in /workspace
catkin_make
source devel/setup.bash
roslaunch fastumi_viz fastumi_viz.launch
```

This brings up, in a single launch:

| Component             | What you see in RViz                                                |
| --------------------- | ------------------------------------------------------------------- |
| RealSense T265        | A red **arrow / axes** showing the live 6-DoF pose of the tracker   |
| `odom_to_path` node   | A cyan **trajectory line** that grows as you move the gripper       |
| `tcp_tf_broadcaster`  | A `tcp_link` frame offset from the T265 — the actual gripper tip    |
| `usb_cam` (GoPro)     | The **live camera image** in an Image panel (what the gripper sees) |
| TF tree               | All frames so you can verify alignment                              |

### Common knobs

```bash
# different webcam device
roslaunch fastumi_viz fastumi_viz.launch video_device:=/dev/video2

# you already have the T265 running elsewhere — just attach RViz + helpers
roslaunch fastumi_viz fastumi_viz.launch t265:=false usb_cam:=false

# custom camera resolution / format
roslaunch fastumi_viz fastumi_viz.launch image_width:=1920 image_height:=1080 pixel_format:=mjpeg
```

### Calibrating the TCP offset

The default `tcp_link` is 10 cm below the T265 (`offset_z=0.10`). To match your physical FastUMI gripper, set the offsets to the same values you'd put in FastUMI's `config.json` (`offset` + `distances.flange_to_tcp`):

```xml
<!-- in fastumi_viz.launch -->
<node name="tcp_tf_broadcaster" pkg="fastumi_viz" type="tcp_tf_broadcaster.py">
  <param name="offset_x" value="0.00"/>
  <param name="offset_y" value="0.00"/>
  <param name="offset_z" value="0.13"/>   <!-- your flange→TCP -->
</node>
```

After you set those, the cyan trajectory in RViz traces the **TCP path** that ends up in `episode_*.hdf5`, so what you see live is exactly what you collect.

### Recording the visualization

Want a video of an entire data-collection session?

```bash
# in another terminal, inside the container
rosbag record -O /workspace/sessions/session1.bag \
    /camera/odom/sample /usb_cam/image_raw /tf /tf_static
```

Replay later with `rosbag play session1.bag` and the same `roslaunch fastumi_viz fastumi_viz.launch t265:=false usb_cam:=false` to scrub through it in RViz.

---

## 7. Troubleshooting

**T265 not detected.** Verify on the host with `lsusb | grep Intel`. Then inside the container:

```bash
rs-enumerate-devices
```

If the T265 still doesn't show up, the most common cause is that you're building with a newer librealsense. This image pins `v2.53.1` specifically for that reason — don't upgrade it.

**GoPro not showing as video device.** Put the GoPro in **Webcam mode** (GoPro Labs firmware). It should appear on the host as `/dev/video*`; check with `v4l2-ctl --list-devices` inside the container.

**RViz / GUI fails with "cannot connect to X server".** Re-run `xhost +local:root` on the host and make sure `DISPLAY` is set before launching the container.

**Permission issues on `/workspace/build`, `/workspace/devel`.** Happens if you built once on the host and once in the container under mismatched UIDs. Either:

```bash
sudo rm -rf workspace/build workspace/devel workspace/install workspace/logs
```

or pass your host UID/GID when building:

```bash
docker build --build-arg USER_UID=$(id -u) --build-arg USER_GID=$(id -g) -t fastumi:noetic .
```

**Networking between container and a real robot on the LAN.** The container already uses `network_mode: host`, so it shares the host's network namespace — no extra config needed.

## 8. Layout

```
fastumi-docker/
├── Dockerfile              # image build recipe (ROS Noetic + librealsense + xvsdk deps)
├── docker-compose.yml      # one-shot run config (GUI + USB + /workspace + /opt/fastumi_sdk)
├── run.sh                  # minimal alternative to compose
├── vendor/                 # drop XVSDK_*amd64*.deb here to bake into the image
├── scripts/
│   ├── entrypoint.sh       # sources ROS overlays, auto-builds workspace
│   ├── setup_fastumi.sh    # clones FastUMI_Data + builds catkin
│   ├── setup_lumos.sh      # installs xvsdk + builds xv_sdk wrapper (Pro Lumos)
│   ├── configure_lumos.sh  # retarget serial in yaml+launch+rviz when you swap trackers
│   └── 99-xvisio.rules     # XVisio USB udev rule baked into the image
└── workspace/              # ← your catkin workspace, bind-mounted to /workspace
    └── src/
        └── fastumi_viz/    # live RViz visualization
            ├── launch/
            │   ├── fastumi_viz.launch   # T265 + GoPro
            │   └── lumos_viz.launch     # XVSDK + GoPro
            ├── rviz/{fastumi,lumos}.rviz
            └── scripts/{odom_to_path,tcp_tf_broadcaster}.py
```
