# ==============================================================================
# ros1-ros2-gateway — Multi-stage ARM64/AMD64 Dockerfile
# Parité stricte : ROS 2 Jazzy (aligné MATLAB R2026b / Fast-DDS 2.14.5)
#                + ROS One (protocole ROS 1 Noetic, binaires APT arm64/amd64)
# Contrainte RPi 4 microSD 16 Go : ZERO compilateur/build dans le stage runtime.
# ==============================================================================

# ------------------------------------------------------------------------------
# STAGE 1 : Builder — Compilation de ros1_bridge C++ uniquement
# ------------------------------------------------------------------------------
FROM ros:jazzy-ros-base-noble AS builder

SHELL ["/bin/bash", "-o", "pipefail", "-o", "errexit", "-c"]
ARG DEBIAN_FRONTEND=noninteractive
# Borner le parallélisme (2 par défaut pour respecter le plafond 6 Go RAM WSL2)
ARG PARALLEL_WORKERS=2
ARG ROS1_BRIDGE_REPO=https://github.com/ros2/ros1_bridge.git
ARG ROS1_BRIDGE_BRANCH=master

# 1. Dépendances build + paquets de messages standards ROS 2 Jazzy
RUN apt-get update && apt-get install -y --no-install-recommends \
    build-essential \
    ca-certificates \
    cmake \
    curl \
    git \
    gnupg \
    pkg-config \
    python3-colcon-common-extensions \
    ros-jazzy-action-msgs \
    ros-jazzy-common-interfaces \
    ros-jazzy-control-msgs \
    ros-jazzy-diagnostic-msgs \
    ros-jazzy-geometry-msgs \
    ros-jazzy-rmw-fastrtps-cpp \
    ros-jazzy-sensor-msgs \
    ros-jazzy-std-msgs \
    ros-jazzy-std-srvs \
    ros-jazzy-tf2-msgs \
    ros-jazzy-trajectory-msgs \
    && rm -rf /var/lib/apt/lists/*

# 2. Dépôt APT ROS One (Université de Bielefeld — binaires natifs arm64 & amd64 sur Noble)
RUN mkdir -p /etc/apt/keyrings \
    && curl -fsSL https://ros.packages.techfak.net/gpg.key -o /etc/apt/keyrings/ros-one-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/ros-one-keyring.gpg] https://ros.packages.techfak.net noble main" \
       > /etc/apt/sources.list.d/ros-one.list \
    && apt-get update && apt-get install -y --no-install-recommends \
    ros-one-actionlib \
    ros-one-common-msgs \
    ros-one-control-msgs \
    ros-one-ros-base \
    ros-one-rosparam \
    ros-one-rostopic \
    ros-one-sensor-msgs \
    ros-one-std-srvs \
    ros-one-tf2-msgs \
    ros-one-trajectory-msgs \
    && rm -rf /var/lib/apt/lists/*

# 3. Clonage et compilation C++ Release de ros1_bridge (interfaces standards uniquement)
WORKDIR /opt/bridge_ws
RUN mkdir -p src \
    && git clone --depth 1 --branch "${ROS1_BRIDGE_BRANCH}" "${ROS1_BRIDGE_REPO}" src/ros1_bridge

RUN unset ROS_DISTRO \
    && source /opt/ros/one/setup.bash \
    && source /opt/ros/jazzy/setup.bash \
    && MAKEFLAGS="-j${PARALLEL_WORKERS}" colcon build \
       --packages-select ros1_bridge \
       --cmake-force-configure \
       --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && strip --strip-unneeded /opt/bridge_ws/install/ros1_bridge/lib/*.so \
       /opt/bridge_ws/install/ros1_bridge/lib/ros1_bridge/* || true

# ------------------------------------------------------------------------------
# STAGE 2 : Runtime allégé (cible Raspberry Pi 4, microSD 16 Go)
# ------------------------------------------------------------------------------
FROM ros:jazzy-ros-base-noble AS runtime

SHELL ["/bin/bash", "-o", "pipefail", "-o", "errexit", "-c"]
ARG DEBIAN_FRONTEND=noninteractive

# Paquets runtime strictement nécessaires (zéro g++, zéro cmake, zéro git)
RUN apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates \
    curl \
    gnupg \
    iputils-ping \
    python3-yaml \
    ros-jazzy-action-msgs \
    ros-jazzy-common-interfaces \
    ros-jazzy-control-msgs \
    ros-jazzy-diagnostic-msgs \
    ros-jazzy-geometry-msgs \
    ros-jazzy-rmw-fastrtps-cpp \
    ros-jazzy-sensor-msgs \
    ros-jazzy-std-msgs \
    ros-jazzy-std-srvs \
    ros-jazzy-tf2-msgs \
    ros-jazzy-trajectory-msgs \
    && mkdir -p /etc/apt/keyrings \
    && curl -fsSL https://ros.packages.techfak.net/gpg.key -o /etc/apt/keyrings/ros-one-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/ros-one-keyring.gpg] https://ros.packages.techfak.net noble main" \
       > /etc/apt/sources.list.d/ros-one.list \
    && apt-get update && apt-get install -y --no-install-recommends \
    ros-one-common-msgs \
    ros-one-control-msgs \
    ros-one-ros-base \
    ros-one-rosparam \
    ros-one-rostopic \
    ros-one-sensor-msgs \
    ros-one-std-srvs \
    ros-one-tf2-msgs \
    ros-one-trajectory-msgs \
    && apt-get clean \
    && rm -rf /var/lib/apt/lists/* /tmp/* /var/tmp/*

# Copie uniquement des binaires compilés depuis le stage builder
COPY --from=builder /opt/bridge_ws/install /opt/bridge_ws/install

# Scripts d'entrée, configurations par défaut et nœuds façade/watchdog
WORKDIR /opt/gateway
COPY docker/entrypoint.sh /opt/gateway/entrypoint.sh
COPY config /opt/gateway/config
COPY facade_nodes /opt/gateway/facade_nodes
RUN chmod +x /opt/gateway/entrypoint.sh

ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    ROS_DOMAIN_ID=42 \
    BRIDGE_CONFIG_FILE=/config/bridge_topics.yaml \
    PYTHONUNBUFFERED=1

ENTRYPOINT ["/opt/gateway/entrypoint.sh"]
CMD ["bridge"]
