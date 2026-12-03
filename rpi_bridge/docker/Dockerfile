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
    python3-empy \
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
# Liste ROS One alignée 1:1 avec le stage runtime (zéro ros-one-ros-base/roslisp/actionlib
# -> mêmes bibliothèques partagées entre builder et runtime, build plus rapide et plus léger)
RUN mkdir -p /etc/apt/keyrings \
    && curl -fsSL https://ros.packages.techfak.net/gpg.key -o /etc/apt/keyrings/ros-one-keyring.gpg \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/ros-one-keyring.gpg] https://ros.packages.techfak.net noble main" \
       > /etc/apt/sources.list.d/ros-one.list \
    && apt-get update && apt-get install -y --no-install-recommends \
    ros-one-common-msgs \
    ros-one-control-msgs \
    ros-one-roscpp \
    ros-one-roslaunch \
    ros-one-rosmaster \
    ros-one-rosmsg \
    ros-one-rosparam \
    ros-one-rospy \
    ros-one-rosservice \
    ros-one-rostopic \
    ros-one-sensor-msgs \
    ros-one-std-srvs \
    ros-one-tf2-msgs \
    ros-one-trajectory-msgs \
    && rm -rf /var/lib/apt/lists/*

# 3. Clonage et patch de compatibilité Jazzy + ROS-O / GCC 13 (Ubuntu 24.04 Noble)
WORKDIR /opt/bridge_ws
COPY docker/patches/ros1_bridge_jazzy_roso.patch /tmp/ros1_bridge_jazzy_roso.patch
RUN mkdir -p src \
    && git clone --depth 1 --branch "${ROS1_BRIDGE_BRANCH}" "${ROS1_BRIDGE_REPO}" src/ros1_bridge \
    && git -C src/ros1_bridge apply /tmp/ros1_bridge_jazzy_roso.patch \
    && rm -f /tmp/ros1_bridge_jazzy_roso.patch

# 4. Compilation C++17 Release (Jazzy rclcpp exige C++17 ; zéro masquage d'erreur)
RUN unset ROS_DISTRO ROS_VERSION \
    && source /opt/ros/one/setup.bash \
    && source /opt/ros/jazzy/setup.bash \
    && MAKEFLAGS="-j${PARALLEL_WORKERS}" colcon build \
       --packages-select ros1_bridge \
       --cmake-force-configure \
       --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD=17 -DBUILD_TESTING=OFF \
    && test -x /opt/bridge_ws/install/ros1_bridge/lib/ros1_bridge/parameter_bridge

# 5. Allègement des symboles ELF uniquement (étape séparée pour ne jamais masquer un échec colcon)
RUN find /opt/bridge_ws/install/ros1_bridge/lib -type f \( -executable -o -name "*.so*" \) \
      ! -name "ros1_bridge_generate_factories" ! -name "*.py" -exec strip --strip-unneeded {} + || true

# ------------------------------------------------------------------------------
# STAGE 2 : Runtime allégé (cible Raspberry Pi 4, microSD 16 Go)
# ------------------------------------------------------------------------------
FROM ros:jazzy-ros-base-noble AS runtime

SHELL ["/bin/bash", "-o", "pipefail", "-o", "errexit", "-c"]
ARG DEBIAN_FRONTEND=noninteractive

# Paquets runtime strictement nécessaires (zéro g++/build-essential, zéro git, zéro ros-one-ros-base/actionlib)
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
    ros-one-roscpp \
    ros-one-roslaunch \
    ros-one-rosmaster \
    ros-one-rosparam \
    ros-one-rospy \
    ros-one-rosservice \
    ros-one-rostopic \
    ros-one-sensor-msgs \
    ros-one-std-srvs \
    ros-one-tf2-msgs \
    ros-one-trajectory-msgs \
    && apt-get clean \
    && rm -rf /var/lib/apt/lists/* /tmp/* /var/tmp/*

# Copie uniquement des binaires compilés depuis le stage builder
COPY --from=builder /opt/bridge_ws/install /opt/bridge_ws/install

# Vérification au build qu'aucune bibliothèque partagée ROS 1 / ROS 2 ne manque dans le stage runtime
RUN unset ROS_DISTRO ROS_VERSION \
    && source /opt/ros/one/setup.bash \
    && source /opt/ros/jazzy/setup.bash \
    && source /opt/bridge_ws/install/local_setup.bash \
    && LDD_OUT="$(ldd /opt/bridge_ws/install/ros1_bridge/lib/ros1_bridge/parameter_bridge)" \
    && printf '%s\n' "${LDD_OUT}" \
    && if printf '%s\n' "${LDD_OUT}" | grep -q "not found"; then \
         echo "[ERROR] Bibliothèques partagées manquantes pour parameter_bridge dans le stage runtime !" >&2; \
         exit 1; \
       fi

# Scripts d'entrée, configurations par défaut et nœuds façade/watchdog
WORKDIR /opt/gateway
COPY docker/entrypoint.sh /opt/gateway/entrypoint.sh
COPY config /opt/gateway/config
COPY facade_nodes /opt/gateway/facade_nodes
RUN chmod +x /opt/gateway/entrypoint.sh

ENV RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    ROS_DOMAIN_ID=42 \
    BRIDGE_CONFIG_FILE=/opt/gateway/config/bridge_topics.yaml \
    PYTHONUNBUFFERED=1

ENTRYPOINT ["/opt/gateway/entrypoint.sh"]
CMD ["bridge"]
