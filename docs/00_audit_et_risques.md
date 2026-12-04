# 00 — Audit Local (Phase 1) & Analyse Critique des Risques (Phase 2)

Date de l'audit : **03/12/2026**  
Poste audité : **PC personnel Windows (développement & supervision MATLAB)**  
Statut global : **GO SOUS RÉSERVES TECHNIQUES MAÎTRISÉES** (3 écarts majeurs détectés et corrigés dès la conception).

---

## 1. Synthèse du diagnostic local (Phase 1 — Lecture seule)

| Domaine | Composant audité | État constaté (vérifié sur le poste) | Impact projet |
| --- | --- | --- | --- |
| **Système** | OS | Microsoft Windows 11 Professionnel `10.0.26300` (Build 26300, 64 bits) | OK |
| **Matériel** | CPU | Intel Core i7-8550U @ 1,80 GHz (4 cœurs / 8 threads) | Limité pour cross-compile C++ QEMU ARM64 |
| **Matériel** | RAM | **15,86 Go total** (**2,80 Go libre** au moment de l'audit) | **Vigilance** : MATLAB + WSL 2/Docker simultanés serrés |
| **Stockage** | Disque `C:\` | **45,83 Go libres** / 237,29 Go (`G:\` : 43,54 Go) | Suffisant, mais éviter les images Docker obèses en local |
| **Réseau** | Interfaces actives | `Wi-Fi` (`192.168.3.8/24`, profil **Public**), `Ethernet` (`I219-V`, déconnectée), **`vEthernet (WSL)`** (`172.24.240.1/20`), **`Ethernet 4` (VirtualBox)** (`192.168.56.1/24`) | **Risque critique DDS** : multi-NIC + multicast bloqué |
| **Réseau** | Pare-feu Windows | Activé sur `Domain`, `Private` et **`Public`** (Wi-Fi en Public) | **Fast DDS Unicast XML + profil Ethernet Privé obligatoires** |
| **SSH** | OpenSSH Windows | `OpenSSH_for_Windows_9.5p2` (`ssh.exe`, `scp.exe` présents). `rsync` absent nativement. `ssh-agent` arrêté, `~/.ssh` sans clé | Déploiement PowerShell via `scp`/`tar\|ssh` ; générer une clé `ed25519` avant accès RPi 4 |
| **MATLAB** | Installations | `R2026a` (minimale, sans ROS) et **`R2026b Update 1` (`26.2.0.3433840`)** | Toujours cibler `R2026b` |
| **MATLAB** | Toolboxes (`ver`) | `MATLAB 26.2`, `MATLAB Copilot 26.2`, **`ROS Toolbox 26.2`**, **`Robotics System Toolbox 26.2`** (`importrobot` / `rigidBodyTree` vérifiés sur `niryo_ned.urdf`) | Poste MATLAB unique du binôme : ROS 2 + jumeau 3D URDF (`importrobot`) garantis (fallback FK pur MATLAB conservé pour les robots génériques hors 6 axes de `TEST-08`) |
| **MATLAB** | ROS 2 & RMW | **ROS 2 Jazzy Jalisco** (`rcl 9.2.3`, `common_interfaces 5.3.5`), RMW défaut **`rmw_fastrtps_cpp`**, **Fast-DDS `2.14.5`** (`fastrtps-2.14.dll`). CycloneDDS `0.10.5` aussi embarqué | **Écart majeur #2** : la RPi 4 **doit** tourner en **ROS 2 Jazzy** (pas Humble/Foxy) + variable **`FASTRTPS_DEFAULT_PROFILES_FILE`** vérifiée dans la DLL |
| **MATLAB** | Compilateur C++ | `mex.getCompilerConfigurations('C++')` = **AUCUN** (MinGW GCC 15.2 de CLion non lié à MATLAB) | Confirme l'impératif **ZÉRO `ros2genmsg`** sous Windows |
| **Docker / WSL** | WSL 2 & Docker | **WSL 2 installé** (`.wslconfig` = 6 Go RAM / 4 vCPU / 2 Go swap). **Docker Desktop 4.92.0** (`docker 29.8.0`, `buildx v0.37.1`) vérifié actif : plateforme native **`linux/amd64`** uniquement (sans `qemu-aarch64` binfmt pré-enregistré) | Confirme le build **ARM64 natif via GitHub Actions** (`ubuntu-24.04-arm`) + image **`amd64-latest`** pour le banc de simulation Windows |
| **Git / GitHub** | CLI & Auth | `git 2.55.0`, `gh 2.104.0` connecté en `https` sur **`enrique-alex`** (scopes `repo`, `workflow`, `gist`, `read:org`) | Prêt pour création dépôt distant après validation visibilité |
| **Antigravity** | IDE & Extensions | `Antigravity IDE 2.5.5` + CLI fonctionnelle. Complétée avec `redhat.vscode-yaml`, `redhat.vscode-xml`, `ms-azuretools.vscode-docker`, `charliermarsh.ruff`, `mathworks.language-matlab` (C/C++ déjà couvert par `clangd` + `cppdebug`) | Environnement léger et complet |
| **Dossiers** | Arborescence locale | `C:\Projets\` existe déjà (contient `Portfolio`) | Emplacement retenu : `C:\Projets\ros1-ros2-gateway` et `C:\Projets\_refs\` |

### Relevé des dépôts de référence (`C:\Projets\_refs\`, clones `--depth 1`)

- **`ned_ros` (`NiryoRobotics/ned_ros`) :**
  - URDF Ned 1 : `niryo_robot_description/urdf/ned/niryo_ned.urdf.xacro` (paramètres : `niryo_ned_param.urdf.xacro`).
  - URDF Ned 2 : `niryo_robot_description/urdf/ned2/niryo_ned2.urdf.xacro` (paramètres : `niryo_ned2_param.urdf.xacro`).
  - **Alerte taille meshes :** `meshes/ned/collada` pèse **37,53 Mo** (`ned2/collada` : 6,76 Mo) contre seulement **0,13 Mo** pour `meshes/ned/stl` (1,94 Mo pour `ned2/stl`). Les `.dae` sont donc **strictement exclus de Git**.
  - Contrôleur standard `ros_control` (`joints_interface/config/ned/niryo_controllers.yaml`) :
    - Articulations : `joint_1` à `joint_6` ;
    - `joint_state_controller` → `/joint_states` (`sensor_msgs/JointState`, **50 Hz**) ;
    - `niryo_robot_follow_joint_trajectory_controller` (`position_controllers/JointTrajectoryController`) → topic commande `trajectory_msgs/JointTrajectory` (`/niryo_robot_follow_joint_trajectory_controller/command`) et action `FollowJointTrajectory`.
  - Services propriétaires clés (pour Couche 2 optionnelle) : `/niryo_robot/joints_interface/calibrate_motors` (`niryo_robot_msgs/SetInt`), `/niryo_robot/learning_mode/activate` (`niryo_robot_msgs/SetBool`), `/niryo_robot/learning_mode/state` (`std_msgs/Bool`), `/niryo_robot_arm_commander/stop_command` (`niryo_robot_msgs/Trigger`), `/niryo_robot_status/robot_status` (`niryo_robot_status/RobotStatus`).
- **`ros1_bridge` (`ros2/ros1_bridge`, `src/parameter_bridge.cpp`) :**
  - Confirmation directe dans le code C++ : `parameter_bridge` lit `topics`, `services_1_to_2`, `services_2_to_1` depuis le **Parameter Server ROS 1** (`rosparam load`), et **ne supporte pas nativement les Actions ROS**.

---

## 2. Analyse critique & verrouillage technique (Phase 2 — Go / No-Go)

### Axe 1 — Viabilité de la Raspberry Pi 4 + microSD 16 Go

Une carte microSD étiquetée « 16 Go » offre **~14,8 Gio utilisables**. Sans discipline stricte, une installation ROS + compilation locale + logs Docker sature la carte en quelques jours et déclenche des corruptions ext4 ou des *OOM kills*.

| Poste de stockage sur la RPi 4 | Budget estimé | Règle de maîtrise |
| --- | --- | --- |
| Ubuntu Server 24.04 LTS ARM64 headless | ~2,6 Gio | Pas de GUI, pas de snaps inutiles (`snapd` nettoyé) |
| Docker Engine + Containerd | ~0,4 Gio | Installation officielle minimale (`docker-ce`, `compose-plugin`) |
| Image runtime multi-stage `ros1-ros2-gateway` | **1,72 Gio** *(mesuré : 347,3 Mo GHCR / 1,85 Go décompressé)* | Multi-stage strict (zéro `g++`, zéro `build/`, zéro `src/`, vérifié CI `#47233153489`) |
| Façades Python (Ned + Watchdog) + scripts | ~0,15 Gio | Couche légère partagée sur la même base |
| Logs Docker (`json-file`) + `journald` | <= 0,15 Gio | Docker `max-size: 10m`, `max-file: 3` (30 Mo max/service) ; `journald` `SystemMaxUse=50M` |
| Swap sur carte SD | **0,0 Gio** | Remplacé par **`zram` en RAM** (zéro usure flash) |
| Rosbags sur la Pi | **0,0 Gio** | Interdiction formelle ; enregistrement uniquement côté PC Windows |
| **Total utilisé** | **~5,0 Gio** | **~9,8 Gio libres (~66 % de marge)** |

**Risque RAM (si RPi 4 = 2 Go ou 4 Go) :**
- Premier boot : exécuter `rpi_bridge/scripts/audit_rpi.sh` pour relever la RAM réelle et vérifier l'absence de sous-alimentation (`vcgencmd get_throttled`, une alim < 5 V / 3 A fait chuter le CPU à 600 MHz et explose la gigue DDS).
- Appliquer `zram` (50 % de la RAM compressée en LZ4 via `linux-modules-extra-raspi` + `zram-tools`) et borner les conteneurs dans `docker-compose.yml` (`mem_limit: 512m` pour `ros1_bridge`, `128m` pour watchdog, `192m` pour façade) afin d'empêcher tout *OOM kill* du démon SSH/Docker.

### Axe 2 — Stratégie de construction de l'image Docker ARM64

**Constat critique :** Docker Desktop 4.92 + `buildx 0.37.1` sont installés sur ce PC Windows, mais l'i7-8550U (4 cœurs basse conso) avec `.wslconfig` plafonné à 6 Go RAM mettrait 45–90 min sous émulation QEMU ARM64 pour compiler `ros1_bridge` C++ (avec risque d'OOM si `-j` non borné).

**Stratégie hybride retenue (la plus robuste) :**
1. **Voie principale — GitHub Actions (`ubuntu-24.04-arm`) → GHCR :** compilation native ARM64 sur runner GitHub (rapide, reproductible, cache de couches), publication automatique vers `ghcr.io/enrique-alex/ros1-ros2-gateway:arm64-latest`. La RPi 4 se contente d'un `docker pull` (~30 s).
2. **Base technique validée en 2026 pour ARM64 + Jazzy :** image officielle `ros:jazzy-ros-base-noble` (multi-arch `amd64`/`arm64`) + dépôt APT communautaire **ROS One (`https://ros.packages.techfak.net`, vérifié actif avec paquets binaires `arm64` pour Ubuntu 24.04 Noble)** sans compiler ROS 1 depuis les sources ! Les stages `builder` et `runtime` partagent exactement la même liste minimale ROS One (`ros-one-roscpp`, `ros-one-rospy`, `ros-one-rosparam`, `ros-one-rostopic`, `ros-one-rosservice`, `ros-one-roslaunch`, `ros-one-rosmaster` + paquets messages `common`/`control`/`sensor`/`std_srvs`/`tf2`/`trajectory`, sans `ros-one-ros-base` ni `roslisp`/`actionlib`), garantissant l'alignement strict des bibliothèques partagées — validé au build via `ldd` sur `parameter_bridge`.
3. **Voie locale de secours :** `docker buildx build --platform linux/arm64` après démarrage de Docker Desktop, avec `--build-arg PARALLEL_WORKERS=2` pour respecter le plafond RAM WSL 2 de 6 Go.

### Axe 3 — Interopérabilité MATLAB R2026b ↔ RPi 4

Trois pièges réels ont été identifiés lors de l'audit :
1. **Distribution ROS 2 (CRITIQUE) :** MATLAB R2026b embarque **ROS 2 Jazzy** (`Fast-DDS 2.14.5`). Les distributions Humble (Fast-DDS 2.6) et Jazzy (Fast-DDS 2.14) ne garantissent pas la compatibilité filaire (hash de types post-Iron, évolution GID). → **Verrouillage impératif sur ROS 2 Jazzy côté RPi 4.**
2. **Variable XML Fast DDS (CRITIQUE) :** l'inspection binaire de `fastrtps-2.14.dll` prouve que MATLAB R2026b lit **`FASTRTPS_DEFAULT_PROFILES_FILE`** et **ignore** `FASTDDS_DEFAULT_PROFILES_FILE` (Fast DDS 3.x). Tous les scripts utilisent donc `FASTRTPS_DEFAULT_PROFILES_FILE`.
3. **Multi-NIC + Pare-feu Windows (CRITIQUE) :** avec 4 interfaces actives (`Wi-Fi Public`, `vEthernet WSL`, `VirtualBox Ethernet 4`, `Ethernet`), la découverte multicast DDS échoue silencieusement. Solution :
   - lien **Ethernet dédié** PC Windows (`192.168.10.10`) ↔ RPi 4 (`192.168.10.2`) en profil Windows **Privé** ;
   - profil XML **Fast DDS Unicast** (`fastdds_windows.xml` et `fastdds_rpi.xml`) avec `<useBuiltinTransports>false</useBuiltinTransports>`, `<interfaceWhiteList>` et `<initialPeersList>` ;
   - alignement strict des politiques **QoS** (`transient_local` sur `/tf_static`, `reliable` sur les commandes trajectoire, matching explicite sur `/joint_states`).

### Axe 4 — Arbitrage « Générique » vs « Niryo Ned » (Correction d'architecture)

**Correction critique détectée sur les Actions :**
L'énoncé initial envisageait de ponter l'action `control_msgs/FollowJointTrajectory` directement via `parameter_bridge`. Or, la lecture du code source `src/parameter_bridge.cpp` confirme que **`parameter_bridge` ne ponte QUE les topics et services — jamais les Actions ROS 1 ↔ ROS 2**.

**Architecture en 2 couches corrigée et validée :**
- **Couche 1 (100 % générique, obligatoire) :** `ros1_bridge` C++ en mode `parameter_bridge` avec liste blanche YAML chargée par `rosparam load` :
  - Topics télémétrie : `/joint_states` (`sensor_msgs/msg/JointState`), `/tf` et `/tf_static` (`tf2_msgs/msg/TFMessage`).
  - Topic commande standard : `/niryo_robot_follow_joint_trajectory_controller/command` (ou topic générique `trajectory_msgs/msg/JointTrajectory` accepté nativement par tout contrôleur `ros_control` `JointTrajectoryController`, y compris Niryo Ned !).
  - Services standards : `std_srvs/*` selon le robot cible.
  - *(Option évolutive documentée : si le responsable exige un retour d'action `FollowJointTrajectory` avec feedback/préemption, ajout d'un nœud pont d'action générique `action_bridge` sans impacter MATLAB ni `ros2genmsg`.)*
- **Couche 2 (façade optionnelle Niryo Ned, activable via profil Compose `ned`) :** nœud Python léger sur la RPi 4 exposant uniquement des interfaces ROS 2 standards vers MATLAB (`std_srvs/Trigger` pour calibration & stop d'urgence, `std_srvs/SetBool` pour le learning mode, `std_msgs/String` JSON pour `RobotStatus`) → **0 % de `ros2genmsg` sous Windows**, et désactivable en une variable pour brancher un autre robot ROS 1 (preuve de généricité !).

### Axe 5 — Stratégie de développement depuis chez soi (sans robot physique)

**État vérifié :** `ROS Toolbox 26.2` et `Robotics System Toolbox 26.2` sont tous deux opérationnels dans MATLAB R2026b (`importrobot('matlab_client/urdf/niryo_ned.urdf')` validé avec les 8 corps / 6 axes révolutes).

**Chaîne de test locale à 2 niveaux (100 % opérationnelle dès aujourd'hui) :**
1. **Niveau A — 100 % MATLAB (zéro Docker, zéro RPi) :** `mock_ned_local.m` publie `/joint_states` à 50 Hz, `/tf` et `/tf_static` (`TransientLocal`) en ROS 2 local (`ROS_DOMAIN_ID=42`), répond aux commandes `trajectory_msgs/JointTrajectory` par interpolation cosinus lisse, et permet de valider `connect_robot.m`, `monitor_joint_states.m`, `send_trajectory.m` et `benchmark_joint_states.m`.
   - `monitor_joint_states.m` charge directement le modèle URDF via `importrobot('niryo_ned.urdf')` (ou `niryo_ned_stl.urdf` après `sync_urdf_from_refs.ps1`) sur ce poste MATLAB unique, et bascule sur un jumeau cinématique pur MATLAB pour les robots génériques hors 6 axes (`TEST-08`).
2. **Niveau B — Validation bridge & généricité (100 % hors MATLAB, idéal pour le binôme) :** `simulation_validation/docker-compose.sim.yml` lance un robot ROS 1 générique (`roscore` + `mock_ros1_robot.py` ou `rosbag play`) connecté au même conteneur `ros1_bridge` que la production, vérifiable entièrement en CLI (`ros2 topic` / `ros2 service`) sans MATLAB.

---

## 3. Décisions & points restant à valider

| Décision | État | Action attendue |
| --- | --- | --- |
| Chemin local `C:\Projets\ros1-ros2-gateway` & `C:\Projets\_refs\` | **Validé & créé** | Workspace actif Antigravity |
| Dépôt GitHub `enrique-alex/ros1-ros2-gateway` | **Créé en Public & synchronisé** | CI multi-arch ARM64 + AMD64 verte, images publiées sur GHCR |
| Poste MATLAB unique (Enrique) | **Acté** (`R2026b` + `ROS Toolbox` + `Robotics System Toolbox`) | Enrique porte `matlab_client/` ; le binôme travaille 100 % hors MATLAB (`rpi_bridge/`, `simulation_validation/`, `docs/`) |
| Clé SSH vers RPi 4 | À créer avant premier déploiement | `ssh-keygen -t ed25519 -C "ros1-ros2-gateway"` |
