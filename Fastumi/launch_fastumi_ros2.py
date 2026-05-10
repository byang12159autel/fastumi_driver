#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""End-to-end orchestrator for the FastUMI -> R1Pro pipeline (ROS2 readout).

What this does, on the host (ROS2 Humble sourced):
  1. Brings up the `fastumi` docker container (starts existing one, or
     creates a new detached one if missing).
  2. Launches xv_sdk inside the container (roslaunch xv_sdk xv_sdk.launch).
  3. Calls clamp/start for each tracker UUID, waits for SLAM to converge,
     then calls color_camera/start for each.
  4. docker-cp's fastumi_tcp_sender.py and fastumi_image_tcp_sender.py into
     the container and starts them (pose+clamp -> port 28999, images -> 28998).
  5. Starts the host-side ROS2 receivers (fastumi_tcp_receiver_ros2.py for
     pose+clamp, fastumi_image_tcp_receiver_ros2.py for images).
  6. Streams logs and on Ctrl-C tears the senders down (host receivers,
     in-container senders). Container is NOT removed; rerun is fast.

Run:
  source /opt/ros/humble/setup.bash
  python3 Fastumi/launch_fastumi_ros2.py

Env (all optional):
  FASTUMI_SERIAL_LEFT, FASTUMI_SERIAL_RIGHT  tracker UUIDs
                                             (default: 002612 / 002624)
  FASTUMI_RECEIVER_IP        host IP visible from container (default 127.0.0.1)
  FASTUMI_TCP_PORT           pose+clamp TCP port (default 28999)
  FASTUMI_IMAGE_TCP_PORT     image TCP port (default 28998)
  FASTUMI_CONTAINER          container name (default fastumi)
  FASTUMI_DOCKER_DIR         path to fastumi-docker (default ../fastumi-docker)
  FASTUMI_SLAM_WAIT_S        seconds to wait for SLAM before color (default 12)
  FASTUMI_ENABLE_COLOR       1 to enable color_camera/start (default 1)
  FASTUMI_DEBUG              passed through to receivers (1 to print rates)

ROS2 topics published on the host once everything is up:
  /fastumi_teleop/left_pose          geometry_msgs/PoseStamped
  /fastumi_teleop/right_pose         geometry_msgs/PoseStamped
  /fastumi_teleop/left_clamp         std_msgs/Float64
  /fastumi_teleop/right_clamp        std_msgs/Float64
  /fastumi_teleop/{left,right}/fisheye/{l,r}/compressed   sensor_msgs/CompressedImage
  /fastumi_teleop/{left,right}/color/compressed           sensor_msgs/CompressedImage
"""
from __future__ import print_function

import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

FASTUMI_DIR = Path(__file__).resolve().parent
REPO_ROOT = FASTUMI_DIR.parent
DOCKER_DIR = Path(os.environ.get("FASTUMI_DOCKER_DIR", REPO_ROOT / "fastumi-docker"))
CONTAINER = os.environ.get("FASTUMI_CONTAINER", "fastumi")
SERIAL_LEFT = os.environ.get("FASTUMI_SERIAL_LEFT", "250801DR48FP25002612")
SERIAL_RIGHT = os.environ.get("FASTUMI_SERIAL_RIGHT", "250801DR48FP25002624")
RECEIVER_IP = os.environ.get("FASTUMI_RECEIVER_IP", "127.0.0.1")
TCP_PORT = os.environ.get("FASTUMI_TCP_PORT", "28999")
IMG_PORT = os.environ.get("FASTUMI_IMAGE_TCP_PORT", "28998")
SLAM_WAIT_S = float(os.environ.get("FASTUMI_SLAM_WAIT_S", "12"))
ENABLE_COLOR = os.environ.get("FASTUMI_ENABLE_COLOR", "1") == "1"


def log(msg):
    print("[launch] {}".format(msg), flush=True)


def _docker_ps_names(all_=False):
    args = ["docker", "ps", "--format", "{{.Names}}"]
    if all_:
        args.insert(2, "-a")
    r = subprocess.run(args, capture_output=True, text=True)
    return r.stdout.split()


def container_running():
    return CONTAINER in _docker_ps_names()


def container_exists():
    return CONTAINER in _docker_ps_names(all_=True)


def docker_exec_bash(cmd, detach=False, check=True, capture=False):
    """Run a bash command inside CONTAINER with ROS1 + workspace sourced."""
    full = ("source /opt/ros/noetic/setup.bash && "
            "source /workspace/devel/setup.bash && "
            + cmd)
    args = ["docker", "exec"]
    if detach:
        args.append("-d")
    args += [CONTAINER, "bash", "-lc", full]
    return subprocess.run(args, check=check, capture_output=capture, text=True)


def ensure_container_up():
    if container_running():
        log("container '{}' already running".format(CONTAINER))
        return
    if container_exists():
        log("starting existing container '{}'".format(CONTAINER))
        subprocess.check_call(["docker", "start", CONTAINER])
        return
    log("no container '{}' found".format(CONTAINER))
    log("please run `cd {} && ./run.sh` once first to build the image and create the container".format(DOCKER_DIR))
    log("(it sets up X11 + USB device cgroups; this script intentionally won't replicate that)")
    sys.exit(1)


def docker_cp(src: Path, dst: str):
    if not src.exists():
        raise SystemExit("missing file: {}".format(src))
    subprocess.check_call(["docker", "cp", str(src), "{}:{}".format(CONTAINER, dst)])


def call_service(uuid, suffix):
    docker_exec_bash(
        "rosservice call /xv_sdk/{}/{} '{{}}' 2>/dev/null || true".format(uuid, suffix),
        check=False,
    )


def wait_topic(topic, timeout=30.0):
    end = time.time() + timeout
    while time.time() < end:
        r = docker_exec_bash("rostopic list 2>/dev/null", check=False, capture=True)
        if topic in (r.stdout or ""):
            return True
        time.sleep(0.5)
    return False


def main():
    if shutil.which("docker") is None:
        raise SystemExit("docker not found in PATH")

    ensure_container_up()

    # 1. always restart xv_sdk clean. Calling slam/start on an already-running
    # xv_sdk re-registers fisheye callbacks and trips an assertion in the SDK
    # ("Last FE<4,32> host time stamp X is greater than this frame Y"). The
    # only reliable mitigation is a fresh process every time.
    log("killing any existing xv_sdk + senders inside container")
    subprocess.run(
        ["docker", "exec", CONTAINER, "bash", "-c",
         "pkill -9 -f xv_sdk_node; pkill -9 -f roslaunch; pkill -9 -f roscore; "
         "pkill -f fastumi_tcp_sender; pkill -f fastumi_image_tcp_sender"],
        check=False,
    )
    time.sleep(2)
    log("starting xv_sdk inside container (roslaunch xv_sdk xv_sdk.launch)")
    docker_exec_bash(
        "nohup roslaunch xv_sdk xv_sdk.launch </dev/null >/tmp/xv_sdk.log 2>&1",
        detach=True,
    )

    # 2. wait for the device namespace to come up (any topic under
    # /xv_sdk/<UUID>/ means the node has detected and registered the device).
    log("waiting for /xv_sdk/<UUID>/ namespace ...")
    found = (wait_topic("/xv_sdk/{}/".format(SERIAL_LEFT), timeout=30)
             or (SERIAL_RIGHT and wait_topic("/xv_sdk/{}/".format(SERIAL_RIGHT), timeout=5)))
    if not found:
        log("WARN: no /xv_sdk/<UUID>/ topics seen. Check /tmp/xv_sdk.log inside container.")

    # 3. slam/start + clamp/start. The YAML auto_start: true blocks only
    # cover known UUIDs; calling /start explicitly is a no-op when SLAM is
    # already running, so it's safe to always do it.
    for uuid in (SERIAL_LEFT, SERIAL_RIGHT):
        if not uuid:
            continue
        log("starting slam on {}".format(uuid))
        call_service(uuid, "slam/start")
        log("starting clamp on {}".format(uuid))
        call_service(uuid, "clamp/start")

    # 4. give SLAM time to converge before turning on RGB (USB starvation risk)
    log("waiting {:.0f}s for SLAM to converge — wiggle the trackers now".format(SLAM_WAIT_S))
    time.sleep(SLAM_WAIT_S)

    # 5. color_camera/start (post-SLAM)
    if ENABLE_COLOR:
        for uuid in (SERIAL_LEFT, SERIAL_RIGHT):
            if not uuid:
                continue
            log("starting color_camera on {}".format(uuid))
            call_service(uuid, "color_camera/start")

    # 6. push & start in-container TCP senders
    log("copying TCP senders into container")
    docker_cp(FASTUMI_DIR / "fastumi_tcp_sender.py", "/tmp/fastumi_tcp_sender.py")
    docker_cp(FASTUMI_DIR / "fastumi_image_tcp_sender.py", "/tmp/fastumi_image_tcp_sender.py")

    env_str = (
        "export "
        "FASTUMI_TCP_RECEIVER_IP={ip} "
        "FASTUMI_TCP_PORT={tp} "
        "FASTUMI_IMAGE_TCP_PORT={ip2} "
        "FASTUMI_SERIAL_LEFT={sl} "
        "FASTUMI_SERIAL_RIGHT={sr}"
    ).format(ip=RECEIVER_IP, tp=TCP_PORT, ip2=IMG_PORT, sl=SERIAL_LEFT, sr=SERIAL_RIGHT)

    log("starting pose+clamp TCP sender in container (port {})".format(TCP_PORT))
    subprocess.run(
        ["docker", "exec", CONTAINER, "bash", "-c", "pkill -f fastumi_tcp_sender.py"],
        check=False,
    )
    docker_exec_bash(
        "{env}; nohup python3 -u /tmp/fastumi_tcp_sender.py "
        "</dev/null >/tmp/tcp_sender.log 2>&1".format(env=env_str),
        detach=True,
    )
    log("starting image TCP sender in container (port {})".format(IMG_PORT))
    subprocess.run(
        ["docker", "exec", CONTAINER, "bash", "-c", "pkill -f fastumi_image_tcp_sender.py"],
        check=False,
    )
    docker_exec_bash(
        "{env}; nohup python3 -u /tmp/fastumi_image_tcp_sender.py "
        "</dev/null >/tmp/img_sender.log 2>&1".format(env=env_str),
        detach=True,
    )

    # 7. start host-side ROS2 receivers
    log("starting ROS2 receivers on host")
    env = os.environ.copy()
    env["FASTUMI_TCP_PORT"] = TCP_PORT
    env["FASTUMI_IMAGE_TCP_PORT"] = IMG_PORT
    cmd_pose = [sys.executable, "-u", str(FASTUMI_DIR / "fastumi_tcp_receiver_ros2.py")]
    cmd_img = [sys.executable, "-u", str(FASTUMI_DIR / "fastumi_image_tcp_receiver_ros2.py")]
    procs = [
        subprocess.Popen(cmd_pose, env=env),
        subprocess.Popen(cmd_img, env=env),
    ]

    stopping = {"v": False}

    def cleanup(*_):
        if stopping["v"]:
            return
        stopping["v"] = True
        log("shutting down")
        for p in procs:
            try:
                p.terminate()
            except Exception:
                pass
        try:
            subprocess.run(
                ["docker", "exec", CONTAINER, "bash", "-c",
                 "pkill -f fastumi_tcp_sender.py; pkill -f fastumi_image_tcp_sender.py"],
                check=False,
            )
        except Exception:
            pass
        for p in procs:
            try:
                p.wait(timeout=5)
            except Exception:
                try:
                    p.kill()
                except Exception:
                    pass
        log("done.")

    signal.signal(signal.SIGINT, lambda *a: (cleanup(), sys.exit(0)))
    signal.signal(signal.SIGTERM, lambda *a: (cleanup(), sys.exit(0)))

    log("")
    log("=== READY ===")
    log("ROS2 topics (host):")
    log("  /fastumi_teleop/{left,right}_pose          geometry_msgs/PoseStamped")
    log("  /fastumi_teleop/{left,right}_clamp         std_msgs/Float64")
    log("  /fastumi_teleop/{left,right}/fisheye/{l,r}/compressed   sensor_msgs/CompressedImage")
    if ENABLE_COLOR:
        log("  /fastumi_teleop/{left,right}/color/compressed          sensor_msgs/CompressedImage")
    log("")
    log("Verify:")
    log("  ros2 topic list | grep fastumi_teleop")
    log("  ros2 topic hz /fastumi_teleop/left_pose")
    log("  ros2 topic hz /fastumi_teleop/left/fisheye/l/compressed")
    log("")
    log("Logs inside container:")
    log("  docker exec {} tail -f /tmp/xv_sdk.log".format(CONTAINER))
    log("  docker exec {} tail -f /tmp/tcp_sender.log".format(CONTAINER))
    log("  docker exec {} tail -f /tmp/img_sender.log".format(CONTAINER))
    log("")
    log("Ctrl-C to stop.")
    log("")

    try:
        while True:
            for p in procs:
                rc = p.poll()
                if rc is not None:
                    log("receiver pid {} exited (rc={}). Shutting down.".format(p.pid, rc))
                    cleanup()
                    return rc or 1
            time.sleep(2.0)
    except KeyboardInterrupt:
        cleanup()
    return 0


if __name__ == "__main__":
    sys.exit(main() or 0)
