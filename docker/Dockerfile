# syntax=docker/dockerfile:1.7
#
# Humanoid Logistics Simulation: pinned development, simulation and CI image.
#
#   base  ROS 2 Jazzy + Gazebo Harmonic (vendor packages) + every runtime and test dependency
#   ci    base + root-friendly git config; used by GitHub Actions and scripts/ci/run_local.sh
#   dev   base + GUI and debugging tools, non-root user mapped to the host UID/GID
#
# The base image is pinned by digest (ADR-1, risk R9). The exact apt versions that were installed
# are written to /opt/hl/versions.lock; docker/versions.lock is a copy of it for the dependency
# register.

ARG BASE_IMAGE=ros:jazzy-ros-base@sha256:c7f97b40c5f31c00622bad14535a1fda6cc4d650f3c4c1b21e898cb68e68f75c

# --------------------------------------------------------------------------------------------
FROM ${BASE_IMAGE} AS base

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    ROS_DISTRO=jazzy

# Keep downloaded .debs in a BuildKit cache so rebuilds do not re-download them.
RUN rm -f /etc/apt/apt.conf.d/docker-clean \
 && echo 'Binary::apt::APT::Keep-Downloaded-Packages "true";' > /etc/apt/apt.conf.d/keep-cache

# Simulation, control, planning, navigation, orchestration and observability stack (WP0.1).
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz \
      ros-jazzy-gz-ros2-control \
      ros-jazzy-ros2-control \
      ros-jazzy-ros2-controllers \
      ros-jazzy-ros2-control-test-assets \
      ros-jazzy-moveit \
      ros-jazzy-navigation2 \
      ros-jazzy-nav2-bringup \
      ros-jazzy-behaviortree-cpp \
      ros-jazzy-foxglove-bridge \
      ros-jazzy-rosbag2-storage-mcap \
      ros-jazzy-xacro \
      ros-jazzy-robot-state-publisher \
      ros-jazzy-joint-state-publisher \
      ros-jazzy-tf2-tools \
      ros-jazzy-diagnostic-aggregator \
      ros-jazzy-diagnostic-updater \
      ros-jazzy-pinocchio \
      ros-jazzy-generate-parameter-library \
      ros-jazzy-realtime-tools \
      ros-jazzy-launch-testing-ament-cmake \
      ros-jazzy-launch-testing-ros \
      ros-jazzy-ament-cmake-gtest \
      ros-jazzy-ament-cmake-gmock \
      ros-jazzy-ament-cmake-pytest \
      ros-jazzy-ament-lint-auto \
      ros-jazzy-ament-lint-common \
      python3-numpy \
      python3-yaml \
      python3-psutil \
      python3-websockets \
      python3-pytest \
      python3-lxml \
      libegl1 \
      libgl1 \
      libgles2 \
      libglvnd0 \
      libglx0 \
      rsync \
 && mkdir -p /opt/hl \
 && dpkg-query -W -f='${Package}=${Version}\n' | sort > /opt/hl/versions.lock

# Viewers used by hl_description/launch/display.launch.py (exec dependencies, so rosdep check in
# CI needs them too). A separate layer keeps the large layer above cached.
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-rviz2 \
      ros-jazzy-joint-state-publisher-gui \
 && dpkg-query -W -f='${Package}=${Version}\n' | sort > /opt/hl/versions.lock

# CPU inference for the dynamic-walking policy (hl_control).
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-onnxruntime-vendor \
 && dpkg-query -W -f='${Package}=${Version}\n' | sort > /opt/hl/versions.lock

# Isolate this container's DDS traffic from any ROS installation on the host (the dev host has
# Jazzy and Kilted installed natively). Overridable at run time.
# GZ_IP keeps gz-transport discovery on the loopback interface: with host networking, Gazebo
# otherwise multicasts on the default route's interface, which fails behind a VPN and would
# expose the simulation to the network.
ENV ROS_DOMAIN_ID=42 \
    ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
    GZ_IP=127.0.0.1 \
    RCUTILS_COLORIZED_OUTPUT=1 \
    COLCON_DEFAULTS_FILE=/workspaces/humanoid-logistics/colcon_defaults.yaml \
    HL_WS=/workspaces/humanoid-logistics

COPY docker/entrypoint.sh /usr/local/bin/hl-entrypoint
RUN chmod 0755 /usr/local/bin/hl-entrypoint
ENTRYPOINT ["/usr/local/bin/hl-entrypoint"]
CMD ["bash"]
WORKDIR /workspaces/humanoid-logistics

# --------------------------------------------------------------------------------------------
FROM base AS ci

# CI mounts a checkout that belongs to another UID.
RUN git config --system --add safe.directory '*'

# --------------------------------------------------------------------------------------------
FROM base AS dev

ARG USERNAME=dev
ARG USER_UID=1000
ARG USER_GID=1000

RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt,sharing=locked \
    apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-rqt-graph \
      ros-jazzy-rqt-controller-manager \
      gdb \
      ccache \
      clang-format \
      mesa-utils \
      bash-completion \
      less \
      vim-tiny \
      sudo

# Ubuntu 24.04 images ship a user 'ubuntu' with UID 1000; replace it with a user that matches the
# host so files written to the bind-mounted workspace keep the host owner.
RUN if id -u ubuntu >/dev/null 2>&1; then userdel -r ubuntu; fi \
 && if ! getent group "${USER_GID}" >/dev/null; then groupadd --gid "${USER_GID}" "${USERNAME}"; fi \
 && useradd --uid "${USER_UID}" --gid "${USER_GID}" --create-home --shell /bin/bash "${USERNAME}" \
 && echo "${USERNAME} ALL=(root) NOPASSWD:ALL" > "/etc/sudoers.d/${USERNAME}" \
 && chmod 0440 "/etc/sudoers.d/${USERNAME}" \
 && git config --system --add safe.directory '*'

ENV CCACHE_DIR=/home/${USERNAME}/.ccache \
    CMAKE_C_COMPILER_LAUNCHER=ccache \
    CMAKE_CXX_COMPILER_LAUNCHER=ccache

# Pre-create the ccache mount point so the named volume is initialised with the user's ownership.
RUN install -d -o "${USER_UID}" -g "${USER_GID}" "/home/${USERNAME}/.ccache"

USER ${USERNAME}
RUN rosdep update --rosdistro jazzy \
 && echo 'source /usr/local/bin/hl-entrypoint --source-only' >> "/home/${USERNAME}/.bashrc"
