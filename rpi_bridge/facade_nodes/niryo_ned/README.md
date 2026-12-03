# Couche 2 (optionnelle) — Façade Niryo Ned

Ce dossier implémente la **Couche 2 optionnelle** de la passerelle. Elle n'est démarrée que si le profil Docker Compose `ned` est activé (`docker compose --profile ned up -d`).

## Objectif architectural

Permettre à **MATLAB R2026b sous Windows** d'appeler les fonctions spécifiques du bras **Niryo Ned** (calibration moteurs, learning mode, arrêt d'urgence logiciel, diagnostic matériel `RobotStatus`) **sans jamais utiliser `ros2genmsg` ni installer de compilateur C++**.

## Table de correspondance (Interfaces ROS 2 standards ↔ Services/Topics ROS 1 Niryo)

| Interface ROS 2 exposée à MATLAB | Type ROS 2 standard | Cible ROS 1 Niryo Ned (vérifiée dans `ned_ros`) |
| --- | --- | --- |
| `/gateway/ned/calibrate` | `std_srvs/srv/Trigger` | `/niryo_robot/joints_interface/calibrate_motors` (`niryo_robot_msgs/SetInt`, `value=1` auto) |
| `/gateway/ned/learning_mode` | `std_srvs/srv/SetBool` | `/niryo_robot/learning_mode/activate` (`niryo_robot_msgs/SetBool`) |
| `/gateway/ned/stop` | `std_srvs/srv/Trigger` | `/niryo_robot_arm_commander/stop_command` (`niryo_robot_msgs/Trigger`) |
| `/gateway/ned/status_json` | `std_msgs/msg/String` | `/niryo_robot_status/robot_status` (`niryo_robot_status/RobotStatus`) sérialisé en JSON |

> **Note de généricité :** pour tout autre robot ROS 1, ne pas activer `--profile ned`. La Couche 1 (`ros1_bridge` en mode `parameter_bridge`) fonctionne de manière totalement autonome.
