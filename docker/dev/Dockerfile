FROM osrf/ros:humble-desktop

SHELL ["/bin/bash", "-c"]
ENV DEBIAN_FRONTEND=noninteractive

# Keep the image source-independent. The a2r_mocap repository is bind-mounted
# at /workspace at runtime, so the image contains only the reusable toolchain.
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    cmake \
    git \
    iproute2 \
    iputils-ping \
    libeigen3-dev \
    pkg-config \
    python3-colcon-common-extensions \
    python3-dev \
    python3-pip \
    pybind11-dev \
    python3-rosdep \
    && rm -rf /var/lib/apt/lists/*

# Jammy's packaged pip is too old for current PEP 517 isolated builds.
RUN python3 -m pip install --no-cache-dir "pip==24.3.1" "viser==1.1.1"

WORKDIR /workspace

# Interactive development shells always get the ROS 2 Humble environment.
# If the mounted workspace has already been built, source its overlay too.
RUN git config --system --add safe.directory /workspace && cat >> /root/.bashrc <<'BASHRC'
source /opt/ros/humble/setup.bash
if [ -f /workspace/install/setup.bash ]; then
    source /workspace/install/setup.bash
fi
BASHRC

CMD ["/bin/bash"]
