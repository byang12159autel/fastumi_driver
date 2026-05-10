# FastUMI development image
# ----------------------------------------------------------------------------
# Ubuntu 20.04 + ROS Noetic + librealsense 2.53.1 (T265 support)
#             + realsense2_camera 2.3.2 + usb_cam + Python 3.8 (FastUMI env)
# ----------------------------------------------------------------------------
FROM osrf/ros:noetic-desktop-full

ARG DEBIAN_FRONTEND=noninteractive
ARG LIBREALSENSE_VERSION=v2.53.1
ARG REALSENSE_ROS_VERSION=2.3.2

ENV LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    TZ=Etc/UTC \
    ROS_DISTRO=noetic \
    SHELL=/bin/bash

# ---- Base tooling ----------------------------------------------------------
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential \
        cmake \
        git \
        curl \
        wget \
        ca-certificates \
        gnupg2 \
        lsb-release \
        sudo \
        vim \
        nano \
        tmux \
        htop \
        usbutils \
        pkg-config \
        libssl-dev \
        libusb-1.0-0-dev \
        libudev-dev \
        libgtk-3-dev \
        libglfw3-dev \
        libgl1-mesa-dev \
        libglu1-mesa-dev \
        at \
        udev \
        ffmpeg \
        v4l-utils \
        rsync \
        python3-pip \
        python3-dev \
        python3-setuptools \
        python3-wheel \
    && rm -rf /var/lib/apt/lists/*

# ---- ROS packages required by FastUMI --------------------------------------
RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-catkin-tools \
        python3-rosdep \
        python3-rospkg \
        python3-rosinstall \
        python3-rosinstall-generator \
        python3-wstool \
        ros-noetic-geometry-msgs \
        ros-noetic-sensor-msgs \
        ros-noetic-nav-msgs \
        ros-noetic-cv-bridge \
        ros-noetic-image-transport \
        ros-noetic-camera-info-manager \
        ros-noetic-usb-cam \
        ros-noetic-rviz \
        ros-noetic-tf \
        ros-noetic-tf2-ros \
        ros-noetic-ddynamic-reconfigure \
        ros-noetic-diagnostic-updater \
    && rm -rf /var/lib/apt/lists/*

# ---- XVisio (XVSDK) build/runtime deps for FastUMI Pro Lumos ---------------
# These mirror what xv/scripts/install-ros1.sh apt-installs.
RUN apt-get update && apt-get install -y --no-install-recommends \
        tree \
        autoconf \
        libtool \
        rapidjson-dev \
        libeigen3-dev \
        libopencv-dev \
        libjpeg-dev \
        zlib1g-dev \
        libboost-thread-dev \
        libboost-filesystem-dev \
        libboost-system-dev \
        libboost-program-options-dev \
        libboost-date-time-dev \
        liboctomap-dev \
        doxygen \
        libcxsparse3 \
        libsuitesparse-dev \
    && rm -rf /var/lib/apt/lists/*

# ---- Build librealsense v2.53.1 (last release with T265 support) -----------
WORKDIR /opt
RUN git clone --depth 1 --branch ${LIBREALSENSE_VERSION} \
        https://github.com/IntelRealSense/librealsense.git \
    && cd librealsense \
    && mkdir build && cd build \
    && cmake .. \
        -DCMAKE_BUILD_TYPE=Release \
        -DBUILD_EXAMPLES=true \
        -DBUILD_GRAPHICAL_EXAMPLES=true \
        -DBUILD_WITH_TM2=true \
        -DFORCE_LIBUVC=true \
    && make -j"$(nproc)" \
    && make install \
    && ldconfig \
    && install -m 0644 /opt/librealsense/config/99-realsense-libusb.rules \
        /etc/udev/rules.d/99-realsense-libusb.rules \
    && install -m 0644 /opt/librealsense/config/99-realsense-d4xx-mipi-dfu.rules \
        /etc/udev/rules.d/99-realsense-d4xx-mipi-dfu.rules 2>/dev/null || true

# ---- Build realsense2_camera 2.3.2 inside a catkin workspace ---------------
# Using a separate overlay so that the user's /workspace stays clean.
ENV RS_WS=/opt/realsense_ros_ws
RUN mkdir -p ${RS_WS}/src \
    && cd ${RS_WS}/src \
    && git clone --depth 1 --branch ${REALSENSE_ROS_VERSION} \
        https://github.com/IntelRealSense/realsense-ros.git \
    && git clone --depth 1 \
        https://github.com/pal-robotics/ddynamic_reconfigure.git \
    && cd ${RS_WS} \
    && /bin/bash -c "source /opt/ros/${ROS_DISTRO}/setup.bash \
        && catkin_make install -DCMAKE_BUILD_TYPE=Release -j$(nproc)" \
    && rm -rf ${RS_WS}/build ${RS_WS}/devel

# ---- (Optional) Bake the XVSDK .deb into the image at build time -----------
# Drop your .deb into ./vendor/ before building (e.g. cp the one shipped with
# FastUMI_Hardware_SDK/xv/sdk/<date>/XVSDK_focal_amd64.deb). The wildcard
# COPY is permissive: if no .deb is present the install step is a no-op and
# you can install it at runtime via scripts/setup_lumos.sh instead.
COPY vendor/ /tmp/xvsdk-vendor/
RUN set -e; \
    deb="$(ls /tmp/xvsdk-vendor/XVSDK_*amd64*.deb 2>/dev/null | head -n1 || true)"; \
    if [ -n "${deb}" ]; then \
        echo "[xvsdk] Installing ${deb}"; \
        apt-get update; \
        dpkg -i "${deb}" || apt-get install -y --fix-broken; \
        rm -rf /var/lib/apt/lists/*; \
    else \
        echo "[xvsdk] No vendor deb found; install at runtime with setup_lumos.sh"; \
    fi; \
    rm -rf /tmp/xvsdk-vendor

# Install the xvisio udev rule so VID 0x040e devices are user-accessible.
COPY scripts/99-xvisio.rules /etc/udev/rules.d/99-xvisio.rules
RUN chmod 0644 /etc/udev/rules.d/99-xvisio.rules

# ---- Python (FastUMI) dependencies -----------------------------------------
# FastUMI recommends Python 3.8; Ubuntu 20.04 ships with 3.8 natively.
#
# setuptools >= 70 breaks on Python 3.8 because focal's importlib_metadata
# is too old. Pin to the last 3.8-friendly major and refresh
# importlib-metadata via pip at the same time.
RUN python3 -m pip install --no-cache-dir --upgrade \
        "pip<24.1" \
        "setuptools<70" \
        wheel \
        "importlib-metadata>=4.12"

# Prefer distro empy over pip (pip's empy==3.3.4 needs newer setuptools than
# Python 3.8 can sanely run).
RUN apt-get update \
    && apt-get install -y --no-install-recommends python3-empy \
    && rm -rf /var/lib/apt/lists/*

# A curated set of the libraries FastUMI's data_collection / processing
# scripts import. Exact pins follow the FastUMI_Data repo where possible.
#
# --ignore-installed PyYAML: focal's python3-yaml is a distutils package
# that pip cannot uninstall; new PyYAML wheels install on top cleanly.
RUN python3 -m pip install --no-cache-dir --ignore-installed PyYAML \
        "numpy<2.0" \
        scipy \
        pandas \
        matplotlib \
        "opencv-python==4.8.1.78" \
        "opencv-contrib-python==4.8.1.78" \
        tqdm \
        h5py \
        zarr \
        imageio \
        imageio-ffmpeg \
        av \
        pillow \
        pyserial \
        requests \
        open3d \
        transforms3d \
        scikit-image \
        scikit-learn \
        rospkg \
        defusedxml \
        netifaces

# rosdep init (safe if already initialised)
RUN rosdep init 2>/dev/null || true

# ---- User setup ------------------------------------------------------------
ARG USERNAME=fastumi
ARG USER_UID=1000
ARG USER_GID=1000
RUN groupadd --gid ${USER_GID} ${USERNAME} \
    && useradd --uid ${USER_UID} --gid ${USER_GID} -m -s /bin/bash ${USERNAME} \
    && echo "${USERNAME} ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/${USERNAME} \
    && chmod 0440 /etc/sudoers.d/${USERNAME} \
    && usermod -aG video,dialout,plugdev ${USERNAME}

USER ${USERNAME}
WORKDIR /home/${USERNAME}

RUN rosdep update || true

# ---- Shell init: source ROS + RealSense overlay on every shell -------------
RUN echo "source /opt/ros/${ROS_DISTRO}/setup.bash" >> /home/${USERNAME}/.bashrc \
 && echo "source ${RS_WS}/install/setup.bash --extend" >> /home/${USERNAME}/.bashrc \
 && echo "if [ -f /workspace/devel/setup.bash ]; then source /workspace/devel/setup.bash --extend; fi" \
        >> /home/${USERNAME}/.bashrc \
 && echo "export ROS_MASTER_URI=\${ROS_MASTER_URI:-http://localhost:11311}" \
        >> /home/${USERNAME}/.bashrc \
 && echo "export ROS_HOSTNAME=\${ROS_HOSTNAME:-localhost}" \
        >> /home/${USERNAME}/.bashrc

# Mount point for the host catkin workspace
VOLUME ["/workspace"]
WORKDIR /workspace

COPY --chown=${USERNAME}:${USERNAME} scripts/entrypoint.sh /usr/local/bin/entrypoint.sh
COPY --chown=${USERNAME}:${USERNAME} scripts/setup_lumos.sh /usr/local/bin/setup_lumos
COPY --chown=${USERNAME}:${USERNAME} scripts/setup_fastumi.sh /usr/local/bin/setup_fastumi
COPY --chown=${USERNAME}:${USERNAME} scripts/configure_lumos.sh /usr/local/bin/configure_lumos
USER root
RUN chmod +x /usr/local/bin/entrypoint.sh \
             /usr/local/bin/setup_lumos \
             /usr/local/bin/setup_fastumi \
             /usr/local/bin/configure_lumos
USER ${USERNAME}

ENTRYPOINT ["/usr/local/bin/entrypoint.sh"]
CMD ["bash"]
