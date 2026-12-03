# Couche 2 (optionnelle) — Façade Niryo Ned

Ce dossier implémente la **Couche 2 optionnelle** de la passerelle. Elle n'est démarrée que si le profil Docker Compose `ned` est activé (`docker compose --env-file .env -f rpi_bridge/docker/docker-compose.yml --profile ned up -d`).

## Objectif architectural

Permettre à **MATLAB R2026b sous Windows** d'appeler les fonctions spécifiques du bras **Niryo Ned** (calibration moteurs, learning mode, arrêt d'urgence logiciel, diagnostic matériel `RobotStatus`) **sans jamais utiliser `ros2genmsg` ni compiler de paquets Catkin Niryo dans le Dockerfile générique**.

## Isolation ROS 1 / ROS 2 & types filaires légers

- `niryo_ros1_types.py` implémente les définitions binaires TCPROS/genpy exactes (avec sommes MD5 vérifiées sur `NiryoRobotics/ned_ros`) pour `niryo_robot_msgs/{SetInt,SetBool,Trigger}` et `niryo_robot_status/RobotStatus`.
- `ros1_ned_worker.py` tourne dans un sous-processus ROS One pur (`/opt/ros/one/setup.bash`, sans `PYTHONPATH` Jazzy) afin d'éviter toute collision Python (`std_msgs`) entre ROS 1 et ROS 2, vérifie `CommandStatus.SUCCESS == 1` sur chaque réponse de service et relaie en continu `/niryo_robot_status/robot_status`.
- `ned_facade_node.py` tourne côté ROS 2 Jazzy et publie `UNKNOWN` (`is_healthy: false`, `source_fresh: false`) dès que `/niryo_robot_status/robot_status` n'est pas reçu ou expire (`NED_STATUS_TIMEOUT_SEC`, défaut 5 s) — **aucun état sain factice n'est jamais fabriqué**.

## Table de correspondance (Interfaces ROS 2 standards ↔ Services/Topics ROS 1 Niryo)

| Interface ROS 2 exposée à MATLAB | Type ROS 2 standard | Cible ROS 1 Niryo Ned (vérifiée dans `ned_ros`) |
| --- | --- | --- |
| `/gateway/ned/calibrate` | `std_srvs/srv/Trigger` | `/niryo_robot/joints_interface/calibrate_motors` (`niryo_robot_msgs/SetInt`, `value=1` auto) |
| `/gateway/ned/learning_mode` | `std_srvs/srv/SetBool` | `/niryo_robot/learning_mode/activate` (`niryo_robot_msgs/SetBool`) |
| `/gateway/ned/stop` | `std_srvs/srv/Trigger` | `/niryo_robot_arm_commander/stop_command` (`niryo_robot_msgs/Trigger`) |
| `/gateway/ned/status_json` | `std_msgs/msg/String` | `/niryo_robot_status/robot_status` (`niryo_robot_status/RobotStatus`) sérialisé en JSON |

> **Note de généricité :** pour tout autre robot ROS 1, ne pas activer `--profile ned`. La Couche 1 (`ros1_bridge` en mode `parameter_bridge`) fonctionne de manière totalement autonome.
