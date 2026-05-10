#!/usr/bin/env bash
# Convenience wrapper that prepares X11 auth and starts the container
# with USB + GUI + workspace mounts. Works even if you don't use compose.
set -e

IMAGE_NAME="${IMAGE_NAME:-fastumi:noetic}"
CONTAINER_NAME="${CONTAINER_NAME:-fastumi}"
WS_HOST="$(pwd)/workspace"

# --- X11 auth ---------------------------------------------------------------
XAUTH=/tmp/.docker.xauth
touch "${XAUTH}"
if command -v xauth >/dev/null 2>&1 && [ -n "${DISPLAY}" ]; then
    xauth nlist "${DISPLAY}" 2>/dev/null | \
        sed -e 's/^..../ffff/' | xauth -f "${XAUTH}" nmerge - >/dev/null 2>&1 || true
fi
chmod 644 "${XAUTH}"
xhost +local:root >/dev/null 2>&1 || true

mkdir -p "${WS_HOST}/src"
touch "$(pwd)/.bash_history"

# --- Build image on first run ----------------------------------------------
# Respect the caller's choice of builder; default to the legacy one so the
# build works even on hosts that enabled BuildKit without installing buildx.
export DOCKER_BUILDKIT="${DOCKER_BUILDKIT:-0}"

if ! docker image inspect "${IMAGE_NAME}" >/dev/null 2>&1; then
    echo "[run.sh] Building image ${IMAGE_NAME} ..."
    docker build \
        --build-arg USER_UID="$(id -u)" \
        --build-arg USER_GID="$(id -g)" \
        -t "${IMAGE_NAME}" .
fi

# --- Reuse existing container if present -----------------------------------
if docker ps -a --format '{{.Names}}' | grep -qx "${CONTAINER_NAME}"; then
    if ! docker ps --format '{{.Names}}' | grep -qx "${CONTAINER_NAME}"; then
        docker start "${CONTAINER_NAME}" >/dev/null
    fi
    exec docker exec -it \
        -e DISPLAY="${DISPLAY}" \
        -e XAUTHORITY=/tmp/.docker.xauth \
        "${CONTAINER_NAME}" bash
fi

# --- First run: create the container ---------------------------------------
exec docker run -it --rm \
    --name "${CONTAINER_NAME}" \
    --hostname fastumi \
    --network host \
    --ipc host \
    --pid host \
    --privileged \
    -e DISPLAY="${DISPLAY}" \
    -e QT_X11_NO_MITSHM=1 \
    -e XAUTHORITY=/tmp/.docker.xauth \
    -e ROS_MASTER_URI=http://localhost:11311 \
    -e ROS_HOSTNAME=localhost \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -v "${XAUTH}:/tmp/.docker.xauth:rw" \
    -v /dev:/dev \
    -v /run/udev:/run/udev:ro \
    -v "${WS_HOST}:/workspace" \
    -v "$(pwd)/scripts:/opt/fastumi-docker-scripts:ro" \
    -v "${FASTUMI_SDK_DIR:-$(cd "$(dirname "$0")/.." && pwd)/FastUMI_Hardware_SDK}:/opt/fastumi_sdk:ro" \
    -v "$(pwd)/.bash_history:/home/fastumi/.bash_history" \
    --device-cgroup-rule='c 81:* rmw' \
    --device-cgroup-rule='c 189:* rmw' \
    -w /workspace \
    "${IMAGE_NAME}" \
    bash
