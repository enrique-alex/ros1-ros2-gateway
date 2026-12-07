# ros1-ros2-gateway

Passerelle embarquée générique **ROS 1 / ROS 2** sur **Raspberry Pi 4 (ARM64, microSD 16 Go)** permettant de superviser et piloter depuis **MATLAB R2026b (ROS 2 Jazzy natif)** un bras **Niryo Ned (ROS 1)** ainsi que tout autre robot ROS 1 standard.

Projet intégrateur : **Polytech Lille, 4e année**.

---

## Jumeau numérique « NedTwin »

![Démonstration du jumeau numérique NedTwin](docs/img/nedtwin_demo.gif)

L'application MATLAB programmatique **`NedTwin`** (`matlab_client/+nedtwin/`, basée sur `uifigure`, zéro fichier `.mlapp` binaire) combine quatre fonctions d'ingénierie en temps réel sans aucun `receive()` bloquant :

- **Refléter :** rendu 3D STL (`Ned 1`, `Ned 2`, `Universal UR5e` ou URDF externe), 6 jauges articulaires avec alertes de proximité butées, courbes glissantes et synoptique vivant à 4 étages (`Ned ROS 1 > RPi 4 > Fast DDS > MATLAB`).
- **Anticiper :** 3 robots superposés (réel opaque, consigne bleue, prévisualisation orange animée), saisie articulaire ou cartésienne (`inverseKinematics`), lois quintique/trapézoïdale, porte de sécurité **`SafetyGate`** à 5 verrous réglables à chaud (bornes, vitesse, auto-collision SRDF, plan de table, singularité) et **mode apprentissage** (capture et relecture de séquences multi-points).
- **Diagnostiquer :** erreur de suivi par axe (RMS, crête, temps d'établissement à 1 deg), trace 3D du TCP réel face à la trace prévue, histogramme de période DDS et arrêt d'urgence logiciel `/gateway/ned/stop`.
- **Rejouer :** enregistreur de vol côté PC Windows (`.mat` et `.csv`, 0 octet sur la microSD de la RPi 4), mode `REPLAY` hors ligne (`x0,25` à `x4,0`) et export vidéo `.mp4` / `.gif`.

Voir la spécification complète, l'audit R2026b et les budgets mesurés dans [`docs/07_jumeau_numerique.md`](docs/07_jumeau_numerique.md).

---

## Architecture 3 nœuds

```text
+-----------------------------------+        Ethernet dédié (192.168.10.x/24)        +-----------------------------------------+        Ethernet / LAN robot (ROS 1)        +------------------------------------+
|  Poste Windows (PC Supervision)   | <============================================> |  Raspberry Pi 4 (Passerelle ARM64)      | <========================================> |  Robot ROS 1 (Niryo Ned / Générique)|
|  MATLAB R2026b + ROS Toolbox      |   ROS 2 Jazzy · Fast DDS 2.14.5 (UDPv4 Unicast)|  Ubuntu Server 24.04 ARM64 (headless)   |   ROS 1 XMLRPC / TCPROS (ROS_MASTER_URI)   |  roscore + ros_control             |
|  RMW : rmw_fastrtps_cpp           |   FASTRTPS_DEFAULT_PROFILES_FILE               |  Docker (--net=host, /dev/shm)          |   /etc/hosts (résolution hostname robot)   |  /joint_states (50 Hz), /tf        |
|  Zéro ros2genmsg (interfaces std) |   ROS_DOMAIN_ID=42                             |  - Couche 1 : ros1_bridge (générique)   |                                            |  JointTrajectoryController         |
+-----------------------------------+                                                |  - Couche 2 : façade Ned (optionnelle)  |                                            +------------------------------------+
                                                                                     |  - Watchdog réseau & fail-safe          |
                                                                                     +-----------------------------------------+
```

## Principes techniques verrouillés

1. **Parité de distribution ROS 2 (critique) :** MATLAB R2026b embarque **ROS 2 Jazzy** (`Fast-DDS 2.14.5`, `rmw_fastrtps_cpp`). Le conteneur passerelle sur RPi 4 cible **ROS 2 Jazzy + ROS One (compatible protocole ROS 1 Noetic)** sur Ubuntu 24.04 ARM64 afin d'éliminer tout risque d'incompatibilité filaire inter-distributions (Humble ↔ Jazzy).
2. **Architecture découplée en 2 couches :**
   - **Couche 1 (100 % générique) :** `ros1_bridge` C++ (`parameter_bridge`, liste blanche YAML chargée sur le Parameter Server ROS 1 via `rosparam load`) pour les topics/services standards (`sensor_msgs/JointState`, `tf2_msgs/TFMessage`, `trajectory_msgs/JointTrajectory`, `std_srvs/*`).
   - **Couche 2 (optionnelle, spécifique Niryo Ned) :** façade Python légère traduisant les services/états propriétaires Niryo (`calibrate_motors`, `learning_mode`, `RobotStatus`) vers des interfaces ROS 2 standards (`std_srvs/Trigger`, `std_srvs/SetBool`, `std_msgs/String` JSON), avec **aucune dépendance à `ros2genmsg` sous Windows**.
3. **Discipline stricte carte microSD 16 Go (RPi 4) :**
   - OS **Ubuntu Server 24.04 LTS 64-bit headless** (sans bureau graphique).
   - **Zéro compilation `colcon` sur la Pi** : image multi-stage ARM64 construite via GitHub Actions (`ubuntu-24.04-arm`) ou `docker buildx` sur poste de développement.
   - Rotation stricte des logs Docker (`json-file`, `max-size: 10m`, `max-file: 3`), `journald` plafonné à 50 Mo, `zram` en RAM (zéro swapfile sur microSD), aucun `rosbag` stocké sur la SD.
4. **Réseau déterministe sous Windows :** profil XML Fast DDS Unicast (`FASTRTPS_DEFAULT_PROFILES_FILE`) avec `interfaceWhiteList` + `initialPeersList` pour contourner le multi-cartes (`Wi-Fi`, `vEthernet WSL`, `VirtualBox`) et les blocages multicast du pare-feu Windows Defender.

---

## Arborescence du dépôt

| Dossier | Rôle |
| --- | --- |
| [`docs/`](docs/) | Audit local & risques, questions enseignant, CdC, architecture réseau, planning, guide RPi 4 16 Go, recette |
| [`rpi_bridge/`](rpi_bridge/) | Dockerfile multi-stage ARM64, Compose, liste blanche YAML, Fast DDS RPi, façades optionnelles, scripts d'audit/déploiement |
| [`matlab_client/`](matlab_client/) | Configuration ROS 2 Windows, URDF Ned, simulateur local sans robot (`mock_ned_local.m`), supervision, commande, benchmark |
| [`simulation_validation/`](simulation_validation/) | Banc hors-ligne prouvant l'agnosticité robot (robot ROS 1 générique + rejeu rosbag) |
| [`benchmarks/`](benchmarks/) | Résultats chiffrés (fréquence, gigue, RTT, CPU/RAM/SD RPi 4) |
| [`.agents/skills/`](.agents/skills/) | Skills opérationnels versionnés pour le binôme |

---

## Démarrage rapide (développement chez soi sans robot)

### 1. Lancer le jumeau numérique `NedTwin` en local (sans Docker ni Raspberry Pi)

Depuis MATLAB R2026b :

```matlab
addpath('C:\Projets\ros1-ros2-gateway\matlab_client');
addpath('C:\Projets\ros1-ros2-gateway\matlab_client\src');
addpath('C:\Projets\ros1-ros2-gateway\matlab_client\config');

% Lancement complet en mode MOCK (simulateur ROS 2 local intégré) :
app = nedtwin.launch('Mode', 'mock', 'Model', 'ned');

% Autres modes (bascule également disponible à chaud dans la barre supérieure) :
% app = nedtwin.launch('Mode', 'live',   'Model', 'ned2');
% app = nedtwin.launch('Mode', 'replay', 'Model', 'ned');

% Exécuter les 26 tests unitaires et d'intégration (matlab.unittest) :
results = runtests('C:\Projets\ros1-ros2-gateway\matlab_client\tests');

% Mesurer les 4 budgets de performance sur le poste local :
res = benchmark_nedtwin_budgets('DurationSec', 10.0, 'Visible', true);
```

La façade CLI/légère historique (`mock_ned_local`, `monitor_joint_states`, `send_trajectory`, `benchmark_joint_states`) reste entièrement compatible.

### 2. Déploiement vers la Raspberry Pi 4

```powershell
# 1. Copier .env.example vers .env (ignoré par Git) et adapter les IP réelles
Copy-Item .env.example .env

# 2. Synchroniser rpi_bridge/ vers la RPi 4 via OpenSSH
.\rpi_bridge\scripts\deploy_from_windows.ps1 -RpiHost 192.168.10.2 -RpiUser ubuntu

# 3. Premier audit matériel sur la Pi (RAM réelle, espace SD, alimentation)
ssh ubuntu@192.168.10.2 "bash ~/ros1-ros2-gateway/rpi_bridge/scripts/audit_rpi.sh"
```

## Documentation complète

- [00 : Audit local et analyse critique des risques](docs/00_audit_et_risques.md)
- [01 : Questions à verrouiller avec le responsable](docs/01_questions_responsable.md)
- [02 : Cahier des charges (CdCF et CdCT)](docs/02_cahier_des_charges.md)
- [03 : Architecture réseau, DDS et QoS](docs/03_architecture_reseau.md)
- [04 : Planning agile et répartition binôme](docs/04_gantt_planning.md)
- [05 : Guide Raspberry Pi 4 (microSD 16 Go)](docs/05_guide_rpi4_16go.md)
- [06 : Plan de recette et soutenance](docs/06_recette_et_soutenance.md)
- [07 : Jumeau numérique NedTwin (audit R2026b, architecture et budgets)](docs/07_jumeau_numerique.md)
- [08 : Guide de mise en service de A à Z (chez soi vers salle de TP Polytech)](docs/08_guide_mise_en_service_tp.md)
