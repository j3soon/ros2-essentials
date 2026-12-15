# Base Image: https://hub.docker.com/_/ubuntu/tags?name=22.04
FROM ubuntu:22.04 AS amd64
# Base Image: https://hub.docker.com/_/ubuntu/tags?name=22.04
FROM ubuntu:22.04 AS arm64

# Use docker automatic platform args to select the base image.
# It may be `arm64` or `amd64` depending on the platform.
# Ref: https://docs.docker.com/reference/dockerfile/#automatic-platform-args-in-the-global-scope
FROM $TARGETARCH
ARG TARGETARCH

# Keep downloaded packages for caching purposes
# Ref: https://github.com/moby/buildkit/blob/master/frontend/dockerfile/docs/reference.md#example-cache-apt-packages
RUN rm -f /etc/apt/apt.conf.d/docker-clean; echo 'Binary::apt::APT::Keep-Downloaded-Packages "true";' > /etc/apt/apt.conf.d/keep-cache

# Upgrade packages
# Ref: https://pythonspeed.com/articles/security-updates-in-docker/
# Ref: https://github.com/moby/buildkit/blob/master/frontend/dockerfile/docs/reference.md#example-cache-apt-packages
# Ref: https://github.com/moby/buildkit/issues/1673#issuecomment-1264502398
# Ref: https://github.com/moby/buildkit/issues/1673#issuecomment-1987107404
RUN --mount=type=cache,target=/var/cache/apt,sharing=private \
    apt-get update && apt-get upgrade -y \
    && rm -rf /var/lib/apt/lists/*

# Install common tools
RUN --mount=type=cache,target=/var/cache/apt,sharing=private \
    apt-get update && apt-get install -y \
    curl \
    git \
    git-lfs \
    htop \
    iputils-ping \
    jq \
    nano \
    net-tools \
    netcat-openbsd \
    nmap \
    p7zip-full \
    tmux \
    tree \
    unzip \
    vim \
    wget \
    zip \
    && rm -rf /var/lib/apt/lists/*

# Install Python pip
RUN --mount=type=cache,target=/var/cache/apt,sharing=private \
    apt-get update && apt-get install -y \
    python3-pip \
    && rm -rf /var/lib/apt/lists/*

# ROS version configuration
ARG ROS_DISTRO=humble
ENV ROS_DISTRO=$ROS_DISTRO
# Copy and run ROS installation script
COPY --from=docker_modules /install_ros.sh /tmp/install_ros.sh
RUN --mount=type=cache,target=/var/cache/apt,sharing=private \
    /tmp/install_ros.sh && rm /tmp/install_ros.sh
# Set the CycloneDDS configuration file
ENV CYCLONEDDS_URI=/home/user/cyclonedds.xml

# Setup the required capabilities for the container runtime
# Ref: https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/docker-specialized.html#driver-capabilities
ENV NVIDIA_VISIBLE_DEVICES=all
ENV NVIDIA_DRIVER_CAPABILITIES=all

# Install GUI debugging tools and configure Vulkan
COPY --from=docker_modules /install_x11_opengl_vulkan.sh /tmp/install_x11_opengl_vulkan.sh
RUN --mount=type=cache,target=/var/cache/apt,sharing=private \
    /tmp/install_x11_opengl_vulkan.sh && rm /tmp/install_x11_opengl_vulkan.sh

# Install CUDA Toolkit (not installed by default)
ARG CUDA_TOOLKIT_VERSION=""
# Copy and run CUDA Toolkit installation script
COPY --from=docker_modules /install_cuda_toolkit.sh /tmp/install_cuda_toolkit.sh
RUN --mount=type=cache,target=/var/cache/apt,sharing=private \
    /tmp/install_cuda_toolkit.sh && rm /tmp/install_cuda_toolkit.sh
# Ref: https://docs.nvidia.com/cuda/cuda-installation-guide-linux/#post-installation-actions
ENV PATH="${PATH}:/usr/local/cuda-${CUDA_TOOLKIT_VERSION}/bin"
ENV LD_LIBRARY_PATH="${LD_LIBRARY_PATH}:/usr/local/cuda-${CUDA_TOOLKIT_VERSION}/lib64"

# Arguments for the default user
ARG USERNAME=user
ARG USER_UID=1000

# Install sudo and create a user with sudo privileges
# Ref: https://stackoverflow.com/a/65434659
RUN --mount=type=cache,target=/var/cache/apt,sharing=private \
    apt-get update && apt-get install -y sudo \
    && useradd -m -s /bin/bash -u $USER_UID -G sudo $USERNAME \
    && echo '%sudo ALL=(ALL) NOPASSWD:ALL' >> /etc/sudoers \
    && rm -rf /var/lib/apt/lists/*

USER $USERNAME

# Create user bin directories specified in `~/.profile`
# Together with .bashrc, this allows invoking executables in the same shell after installing to either location
RUN mkdir /home/$USERNAME/bin
RUN mkdir -p /home/$USERNAME/.local/bin

# Create cache directories with correct ownership to avoid permission issues after volume mount
RUN mkdir -p /home/$USERNAME/.cache/pip
# Create Gazebo cache directory with correct ownership to avoid permission issues after volume mount
RUN mkdir /home/$USERNAME/.gazebo

# Isaac Sim version configuration
ARG ISAAC_SIM_VERSION=6.1.0
# Ref: https://isaac-sim.github.io/IsaacLab/release/3.0.0/source/setup/installation/index.html#downloaded-isaac-sim-package
ENV ISAACSIM_PATH="/home/$USERNAME/isaacsim"
# Copy and run Isaac Sim installation script
COPY --from=docker_modules --chown=$USERNAME:$USERNAME \
     /install_isaac_sim.sh /tmp/install_isaac_sim.sh
RUN --mount=type=cache,target=/var/cache/apt,sharing=private \
    --mount=type=cache,target=/home/$USERNAME/.cache/pip,sharing=private,uid=$USER_UID,gid=$USER_UID \
    /tmp/install_isaac_sim.sh && rm /tmp/install_isaac_sim.sh
# Set Isaac Sim environment variables
# Ref: https://docs.omniverse.nvidia.com/isaacsim/latest/installation/install_python.html#running-isaac-sim
# Ref: https://github.com/NVIDIA-Omniverse/IsaacSim-dockerfiles/blob/e3c09375c2d110b39c3fab3611352870aa3ce6ee/Dockerfile.2023.1.0-ubuntu22.04#L49-L53
ENV OMNI_USER=admin
ENV OMNI_PASS=admin
ENV OMNI_KIT_ACCEPT_EULA=YES
# Ref: https://isaac-sim.github.io/IsaacLab/release/3.0.0/source/setup/installation/index.html#downloaded-isaac-sim-package
ENV ISAACSIM_PYTHON_EXE="${ISAACSIM_PATH}/python.sh"

# Set TERM to prevent Isaac Lab error during docker build:
#    'ansi+tabs': unknown terminal type.
ENV TERM=xterm-256color
# Isaac Lab version configuration
ARG ISAAC_LAB_VERSION=3.0.0-EA
# Ref: https://isaac-sim.github.io/IsaacLab/release/3.0.0/index.html
ENV ISAACLAB_PATH="/home/$USERNAME/IsaacLab"
COPY --from=docker_modules --chown=$USERNAME:$USERNAME \
     /install_isaac_lab.sh /tmp/install_isaac_lab.sh
RUN --mount=type=cache,target=/var/cache/apt,sharing=private \
    --mount=type=cache,target=/home/$USERNAME/.cache/pip,sharing=private,uid=$USER_UID,gid=$USER_UID \
    /tmp/install_isaac_lab.sh && rm /tmp/install_isaac_lab.sh

# Isaac ROS version configuration
ARG ISAAC_ROS=""
ENV ISAAC_ROS_WS="/home/$USERNAME/workspaces/isaac_ros-dev/"
# Copy and run Isaac ROS installation script
COPY --from=docker_modules --chown=$USERNAME:$USERNAME \
     /install_isaac_ros.sh /tmp/install_isaac_ros.sh
RUN --mount=type=cache,target=/var/cache/apt,sharing=private \
    /tmp/install_isaac_ros.sh && rm /tmp/install_isaac_ros.sh
# Ref: https://nvidia-isaac-ros.github.io/getting_started/dev_env_setup.html

# Install custom tools
RUN --mount=type=cache,target=/var/cache/apt,sharing=private \
    sudo apt-get update && sudo apt-get install -y \
    git-extras \
    && sudo rm -rf /var/lib/apt/lists/*

# Cartographer configuration
ARG CARTOGRAPHER=""
COPY --from=docker_modules --chown=$USERNAME:$USERNAME \
     /install_cartographer.sh /tmp/install_cartographer.sh
RUN --mount=type=cache,target=/var/cache/apt,sharing=private \
    /tmp/install_cartographer.sh && rm /tmp/install_cartographer.sh

# rtabmap configuration
ARG RTABMAP=""
COPY --from=docker_modules --chown=$USERNAME:$USERNAME \
     /install_rtabmap.sh /tmp/install_rtabmap.sh
RUN --mount=type=cache,target=/var/cache/apt,sharing=private \
    /tmp/install_rtabmap.sh && rm /tmp/install_rtabmap.sh

# realsense configuration
ARG REALSENSE=""
COPY --from=docker_modules --chown=$USERNAME:$USERNAME \
     /install_realsense.sh /tmp/install_realsense.sh
RUN --mount=type=cache,target=/var/cache/apt,sharing=private \
    /tmp/install_realsense.sh && rm /tmp/install_realsense.sh

# TODO: Add more commands here
RUN --mount=type=cache,target=/var/cache/apt,sharing=private \
    sudo apt-get update && sudo apt-get install -y \
    iproute2 libeigen3-dev python3-venv \
    ros-$ROS_DISTRO-rosbag2 ros-$ROS_DISTRO-rosidl-generator-dds-idl \
    && sudo rm -rf /var/lib/apt/lists/*
COPY --from=sysid_hal --chown=$USERNAME:$USERNAME / /home/$USERNAME/sysid-hal/source/
RUN cd /home/$USERNAME/sysid-hal \
    && . /opt/ros/$ROS_DISTRO/setup.sh \
    && CMAKE_BUILD_PARALLEL_LEVEL=4 colcon build --parallel-workers 2 --base-paths \
        source/unitree_ros2/cyclonedds_ws/src/unitree/unitree_api \
        source/unitree_ros2/cyclonedds_ws/src/unitree/unitree_go \
        source/ros2_ws/src/dls2_interface source/ros2_ws/src/go2_hal \
        --cmake-args -DBUILD_TESTING=OFF
RUN --mount=type=cache,target=/home/$USERNAME/.cache/pip,sharing=private,uid=$USER_UID,gid=$USER_UID \
    python3 -m venv --system-site-packages /home/$USERNAME/sysid-collector \
    && /home/$USERNAME/sysid-collector/bin/python -m pip install \
        'torch==2.11.0+cpu' --extra-index-url https://download.pytorch.org/whl/cpu \
    && /home/$USERNAME/sysid-collector/bin/python -m pip install \
        'mujoco==3.13.0' 'readchar==4.2.1'
# Install optional calibration environments after the hardware stack.
ARG SYSID_SIMULATION="YES"
COPY --chown=$USERNAME:$USERNAME install_simulation.sh /tmp/install_simulation.sh
RUN --mount=type=bind,from=sysid_identification,source=pixi.toml,target=/tmp/sysid/pixi.toml \
    --mount=type=bind,from=sysid_identification,source=pixi.lock,target=/tmp/sysid/pixi.lock \
    --mount=type=bind,from=sysid_identification,source=sysid_isaaclab/pace-sim2real/source/pace_sim2real,target=/tmp/sysid/pace_sim2real \
    --mount=type=cache,target=/home/$USERNAME/.cache/pip,sharing=private,uid=$USER_UID,gid=$USER_UID \
    --mount=type=cache,target=/home/$USERNAME/.cache/rattler,sharing=private,uid=$USER_UID,gid=$USER_UID \
    bash /tmp/install_simulation.sh && rm /tmp/install_simulation.sh
COPY --chown=$USERNAME:$USERNAME \
     .bashrc /home/$USERNAME/.bashrc
# TODO: Copy additional files here
# NVIDIA OpenUSD Tools configuration
ARG NV_OPENUSD=""
COPY --from=docker_modules --chown=$USERNAME:$USERNAME \
     /install_nv_openusd.sh /tmp/install_nv_openusd.sh
RUN --mount=type=cache,target=/var/cache/apt,sharing=private \
    /tmp/install_nv_openusd.sh && rm /tmp/install_nv_openusd.sh

# Newton Tools configuration
ARG NEWTON_TOOLS=""
COPY --from=docker_modules --chown=$USERNAME:$USERNAME \
     /install_newton_tools.sh /tmp/install_newton_tools.sh
RUN --mount=type=cache,target=/var/cache/apt,sharing=private \
    --mount=type=cache,target=/home/$USERNAME/.cache/pip,sharing=private,uid=$USER_UID,gid=$USER_UID \
    /tmp/install_newton_tools.sh && rm /tmp/install_newton_tools.sh

# Claude Code CLI configuration
ARG CLAUDE_CODE=""
ENV IS_SANDBOX=1
ENV PATH="/home/$USERNAME/.local/bin:${PATH}"
# Use the local shell config as a cache marker when this module is disabled.
ARG CLAUDE_CODE_RELEASE_SOURCE=${CLAUDE_CODE:+https://downloads.claude.ai/claude-code-releases/latest}
ADD ${CLAUDE_CODE_RELEASE_SOURCE:-.bashrc} /tmp/claude-code-latest-version
COPY --from=docker_modules --chown=$USERNAME:$USERNAME \
     /install_claude_code.sh /tmp/install_claude_code.sh
RUN --mount=type=cache,target=/var/cache/apt,sharing=private \
    /tmp/install_claude_code.sh && rm /tmp/install_claude_code.sh
# Codex CLI configuration
ARG CODEX=""
# Use the local shell config as a cache marker when this module is disabled.
ARG CODEX_RELEASE_SOURCE=${CODEX:+https://registry.npmjs.org/@openai%2Fcodex/latest}
ADD ${CODEX_RELEASE_SOURCE:-.bashrc} /tmp/openai-codex-latest.json
COPY --from=docker_modules --chown=$USERNAME:$USERNAME \
     /install_codex.sh /tmp/install_codex.sh
RUN --mount=type=cache,target=/var/cache/apt,sharing=private \
    /tmp/install_codex.sh && rm /tmp/install_codex.sh
# OpenCode CLI configuration
ARG OPENCODE=""
# Use the local shell config as a cache marker when this module is disabled.
ARG OPENCODE_RELEASE_SOURCE=${OPENCODE:+https://registry.npmjs.org/opencode-ai/latest}
ADD ${OPENCODE_RELEASE_SOURCE:-.bashrc} /tmp/opencode-latest.json
COPY --from=docker_modules --chown=$USERNAME:$USERNAME \
     /install_opencode.sh /tmp/install_opencode.sh
RUN --mount=type=cache,target=/var/cache/apt,sharing=private \
    /tmp/install_opencode.sh && rm /tmp/install_opencode.sh
# Pi Coding Agent configuration
ARG PI=""
# Use the local shell config as a cache marker when this module is disabled.
ARG PI_RELEASE_SOURCE=${PI:+https://registry.npmjs.org/@earendil-works%2Fpi-coding-agent/latest}
ADD ${PI_RELEASE_SOURCE:-.bashrc} /tmp/pi-coding-agent-latest.json
COPY --from=docker_modules --chown=$USERNAME:$USERNAME \
     /install_pi.sh /tmp/install_pi.sh
RUN --mount=type=cache,target=/var/cache/apt,sharing=private \
    /tmp/install_pi.sh && rm /tmp/install_pi.sh
# TODO: Install more optional development tools here
ENTRYPOINT []
CMD ["/bin/bash"]
