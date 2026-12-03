---
name: rpi4-16gb-docker-bridge
description: Règles impératives pour construire, configurer et exploiter la passerelle ros1_bridge (ROS 1 <-> ROS 2 Jazzy) dans Docker ARM64 sur Raspberry Pi 4 avec carte microSD 16 Go.
---

# Skill : Passerelle Docker ARM64 sur Raspberry Pi 4 (microSD 16 Go)

## 1. Contraintes matérielles non négociables (SD 16 Go + RAM 2/4/8 Go)

- **OS obligatoire :** Ubuntu Server 24.04 LTS 64-bit (`arm64`) **headless** (zéro environnement de bureau, zéro snap superflu).
- **Zéro compilation sur la RPi 4 :** ne jamais exécuter `colcon build` ou `catkin_make` sur la Raspberry Pi 4. La compilation C++ de `ros1_bridge` consomme > 1 Go de RAM par cœur et plusieurs gigaoctets d'artefacts temporaires (risque d'OOM kill et d'usure/saturation de la carte SD).
- **Budget stockage strict :** maintenir au moins **40 % d'espace libre** (~6 Go) sur la carte microSD (14,8 Gio utiles).
  - Rotation Docker obligatoire sur chaque service Compose : `driver: json-file`, `max-size: "10m"`, `max-file: "3"`.
  - `systemd-journald` plafonné (`SystemMaxUse=50M`).
  - **Aucun `rosbag` / `.mcap` enregistré sur la SD de la Pi** : tout enregistrement se fait côté PC Windows (`ros2bagwriter` / `ros2bagrecorder`).
  - **Swap en RAM compressée (`zram`)** au lieu d'un swapfile sur SD (`linux-modules-extra-raspi` + `zram-tools` obligatoires sur Ubuntu Server 24.04 RPi 4), pour absorber les pics mémoire sur RPi 4 2 Go ou 4 Go sans user la flash.

## 2. Parité ROS 2 & Cross-Build ARM64

- **Parité stricte :** MATLAB R2026b embarque **ROS 2 Jazzy** (`Fast-DDS 2.14.5`). L'image Docker de la RPi 4 doit exécuter **ROS 2 Jazzy** (`ros:jazzy-ros-base-noble`) couplé aux paquets binaires ARM64 **ROS One** (`https://ros.packages.techfak.net`, `/opt/ros/one`, compatible protocole ROS 1 Noetic).
- **Multi-stage obligatoire :**
  - Stage `builder` : applique `docker/patches/ros1_bridge_jazzy_roso.patch` (compatibilité Jazzy `get_message_typesupport_handle`, `std::vector<bool>` GCC 13, anti-loopback `getName()`), compile `ros1_bridge` en `Release` avec `-DCMAKE_CXX_STANDARD=17` et parallélisme borné (`MAKEFLAGS="-j2"` sous QEMU/WSL2).
  - Stage `runtime` : ne copie que `/opt/bridge_ws/install` et les bibliothèques runtime strictement nécessaires (aucun compilateur `g++`, aucun `ros-one-ros-base` complet / `roslisp`, aucun dossier `build/` ou `src/`).
- **Stratégie de build :**
  1. Prioritaire : GitHub Actions runner ARM64 natif (`ubuntu-24.04-arm`) publiant sur GHCR (`docker pull` sur la Pi).
  2. Secours local : `docker buildx build --platform linux/arm64` depuis Docker Desktop Windows (WSL 2 plafonné à 6 Go RAM dans `.wslconfig`).

## 3. Règles d'exécution `ros1_bridge` (`parameter_bridge`)

- **Réseau conteneur :** toujours `--net=host` (`network_mode: host`) et montage `/dev/shm:/dev/shm` pour les sockets UDP DDS et XMLRPC/TCPROS.
- **Mode `parameter_bridge` uniquement (pas `dynamic_bridge --bridge-all-topics`) :** évite de saturer la CPU et la bande passante avec des topics non désirés (caméras brutes, logs internes).
- **Chargement de la liste blanche :** `parameter_bridge` lit les paramètres `topics`, `services_1_to_2` et `services_2_to_1` depuis le **Parameter Server ROS 1** (`rosparam load /config/bridge_topics.yaml`), jamais via `--params-file` ROS 2.
- **Limite connue sur les Actions :** `ros1_bridge` ne ponte pas nativement les Actions `actionlib` ↔ `rclcpp_action` (`control_msgs/FollowJointTrajectory`). Utiliser le topic standard `trajectory_msgs/msg/JointTrajectory` en Couche 1, ou un nœud adaptateur d'action dédié si le feedback/préemption d'action est requis.

## 4. Commandes de contrôle sur la RPi 4

```bash
# Audit matériel & disque avant toute opération
bash rpi_bridge/scripts/audit_rpi.sh

# Santé du bridge, topics actifs et espace disque restant
bash rpi_bridge/scripts/healthcheck.sh

# Nettoyage sécurisé des anciennes images Docker
docker image prune -f
```
