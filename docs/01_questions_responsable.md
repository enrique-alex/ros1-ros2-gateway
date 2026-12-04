# 01 — Questions à verrouiller avec le responsable pédagogique

À aborder dès la première séance de cadrage avec l'encadrant Polytech Lille pour lever toute ambiguïté matérielle ou fonctionnelle.

---

## 1. Robot cible (Niryo Ned) et périmètre généricité

1. **Modèle exact et version logicielle du bras :**
   - S'agit-il d'un **Niryo Ned 1**, **Ned 2** ou **Ned 3 Pro** ? *(Les limites articulaires de `joint_2`, `joint_3`, `joint_5` et la distance `hand_tool_joint` diffèrent entre Ned 1 et Ned 2 ; notre client MATLAB utilise actuellement l'enveloppe conservatrice commune.)*
   - Quelle distribution **ROS 1** tourne sur la Raspberry Pi interne du Niryo (Melodic / Noetic) et quelle version de `ned_ros` ?
2. **Second robot / preuve de généricité :**
   - Un autre robot ROS 1 physique est-il disponible en salle TP (ex. TurtleBot, UR, simulateur Gazebo ROS 1), ou la validation de généricité via notre banc Docker ROS 1 (`simulation_validation/`) + `rosbag` suffit-elle ?

## 2. Flux exigés et niveau de pilotage

3. **Mode de commande prioritaire :**
   - La commande de trajectoire via le topic standard `trajectory_msgs/JointTrajectory` (`/niryo_robot_follow_joint_trajectory_controller/command`, 100 % natif `parameter_bridge`) suffit-elle, ou l'usage explicite d'une Action ROS 2 `control_msgs/FollowJointTrajectory` (avec feedback temps réel et annulation) est-il exigé ?
4. **Fonctions spécifiques Niryo Ned (Couche 2) :**
   - Quelles fonctions propriétaires doivent être pilotables depuis MATLAB : calibration moteurs, activation/désactivation du *learning mode*, arrêt d'urgence logiciel, commande pince/préhenseur, lecture `RobotStatus` ?
   - Un flux **caméra** (`/niryo_robot_vision/compressed_video_stream`) fait-il partie du périmètre ou est-il explicitement hors périmètre (recommandé pour préserver la bande passante et la CPU RPi 4) ?

## 3. Matériel Raspberry Pi 4 & réseau de salle TP

5. **Caractéristiques de la Raspberry Pi 4 fournie :**
   - Quantité exacte de **RAM** (2, 4 ou 8 Go) ? *(Sera confirmée par `audit_rpi.sh` au premier boot.)*
   - Disposons-nous d'une alimentation officielle **5 V / 3 A USB-C** (indispensable pour éviter le *throttling* CPU) et d'un **adaptateur USB-Ethernet** si la Pi doit se connecter simultanément au PC Windows et au robot en filaire ?
6. **Topologie réseau autorisée en salle TP :**
   - Peut-on utiliser un **switch Ethernet dédié** (LAN isolé PC Windows + RPi 4 + Niryo Ned, plan IP statique `192.168.10.0/24`), ou le Niryo Ned reste-t-il sur le réseau/Wi-Fi du laboratoire avec une IP imposée ?
   - Le multicast UDP est-il filtré sur le réseau de l'école ? *(Notre profil Fast DDS Unicast nous immunise contre ce filtrage.)*
   - Avons-nous les droits d'accès SSH sur le Niryo Ned (ou au moins son IP et son hostname exact pour `/etc/hosts`) ?

## 4. Soutenance & livrables attendus

7. **Poste de démonstration en soutenance :**
   - Tout le client MATLAB R2026b (`ROS Toolbox` + `Robotics System Toolbox`) tourne sur notre PC portable Windows dédié : confirmer que nous pourrons le brancher en Ethernet sur le switch/RPi 4 le jour de la soutenance (prise secteur + vidéo-projecteur HDMI).
8. **Critères d'évaluation & livrables :**
   - Quels indicateurs de performance sont attendus dans le rapport et la soutenance (fréquence minimale `/joint_states`, latence RTT max, temps de détection de coupure réseau, format des livrables) ?
