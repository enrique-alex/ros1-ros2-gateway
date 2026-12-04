---
name: matlab-ros2-networking
description: Règles réseau et compatibilité MATLAB R2026b ROS Toolbox (ROS 2 Jazzy, Fast DDS 2.14.5 Unicast XML, pare-feu Windows, QoS, zéro ros2genmsg et résolution /etc/hosts ROS 1).
---

# Skill : Réseau MATLAB R2026b (ROS 2 Jazzy) & Interopérabilité DDS

## 1. Spécifications vérifiées du poste Windows MATLAB R2026b

- **Version active :** MATLAB `R2026b Update 1` (ne pas utiliser `R2026a`, qui ne contient pas ROS Toolbox).
- **ROS 2 embarqué :** **ROS 2 Jazzy Jalisco** (`rcl 9.2.3`, `eProsima Fast-DDS 2.14.5`, `Fast-CDR 2.2.6`).
- **RMW par défaut :** `rmw_fastrtps_cpp` (ne pas mélanger avec `rmw_cyclonedds_cpp` sauf bascule synchronisée des deux côtés).
- **Variable XML Fast DDS critique :** `fastrtps-2.14.dll` lit **`FASTRTPS_DEFAULT_PROFILES_FILE`** (et **NON** `FASTDDS_DEFAULT_PROFILES_FILE`, réservée à Fast DDS 3.x). Toujours définir `FASTRTPS_DEFAULT_PROFILES_FILE` avant de créer le premier `ros2node`.
- **Zéro `ros2genmsg` :** aucun compilateur C++ MEX n'est configuré dans MATLAB. Toute l'interface avec le robot doit utiliser exclusivement les types standards natifs (`sensor_msgs/JointState`, `tf2_msgs/TFMessage`, `trajectory_msgs/JointTrajectory`, `std_msgs/*`, `std_srvs/*`, `geometry_msgs/*`).
- **Poste MATLAB unique (Enrique) :** tout `matlab_client/` s'exécute sur le PC Windows d'Enrique (`ROS Toolbox 26.2` + `Robotics System Toolbox 26.2` garantis → `importrobot()` toujours actif pour le Niryo Ned ; le fallback cinématique pur MATLAB sert aux robots génériques hors 6 axes). Le binôme valide sa partie `rpi_bridge/` / `simulation_validation/` sans MATLAB (CLI `ros2 topic`/`ros2 service` dans Docker).

## 2. Profil Fast DDS Unicast Windows (Anti-multicast & Multi-NIC)

Ce PC Windows possède plusieurs interfaces actives (`Wi-Fi`, `Ethernet`, `vEthernet (WSL)`, `VirtualBox Host-Only`) et un pare-feu Windows Defender actif (profil `Public` sur Wi-Fi).

Règles impératives avant tout `ros2node` :
1. Exécuter `setup_ros2_env('Mode', 'rpi', 'RpiIP', '<IP_RPI>', 'LocalIP', '<IP_WIN_ETH>')`.
2. Utiliser `matlab_client/config/fastdds_windows.xml` avec :
   - `<useBuiltinTransports>false</useBuiltinTransports>` (désactive SHM inter-hôtes et découverte multicast aléatoire).
   - `<interfaceWhiteList>` verrouillée sur l'IP Ethernet Windows reliée à la RPi 4.
   - `<initialPeersList>` pointant explicitement sur `<IP_RPI>` (UDPv4 Unicast).
3. Passer le lien Ethernet dédié Windows ↔ RPi 4 en profil réseau **Privé** (ou autoriser les ports UDP DDS correspondant au `ROS_DOMAIN_ID` : pour `ROS_DOMAIN_ID=42`, plage **`17900–17960`** d'après `7400 + 250 * 42`, et non `7400–7500` réservée au domaine 0).

## 3. Alignement QoS obligatoire (MATLAB ↔ `ros1_bridge`)

| Topic | Type | Reliability | Durability | History / Depth |
| --- | --- | --- | --- | --- |
| `/joint_states` | `sensor_msgs/JointState` | `reliable` (ou `besteffort` aligné) | `volatile` | `keeplast` / `10` |
| `/tf` | `tf2_msgs/TFMessage` | `reliable` | `volatile` | `keeplast` / `20` |
| `/tf_static` | `tf2_msgs/TFMessage` | `reliable` | **`transientlocal`** | `keeplast` / `10` |
| `.../command` | `trajectory_msgs/JointTrajectory` | **`reliable`** | `volatile` | `keeplast` / `5` |
| `/gateway/heartbeat` | `std_msgs/Header` | `besteffort` | `volatile` | `keeplast` / `5` |

Rappel DDS : un subscriber `Reliable` ne reçoit **jamais** un publisher `BestEffort` (RxO). En cas de topic visible dans `ros2("topic", "list")` mais muet dans `receive()`, auditer la QoS en priorité.

## 4. Résolution réseau côté ROS 1 (`/etc/hosts`)

ROS 1 annonce les URL XMLRPC par **hostname** (ex. `http://niryo-ned:38123/`). Si la RPi 4 ne résout pas le hostname du robot dans `/etc/hosts` (ou `extra_hosts` Docker), `rostopic list` fonctionne mais `rostopic echo` reste vide. Toujours :
- renseigner `ROBOT_IP` ↔ `ROBOT_HOSTNAME` dans `/etc/hosts` sur la RPi 4 ;
- exporter `ROS_IP=<IP_RPI_COTE_ROBOT>` dans le conteneur bridge.
