# 03 — Architecture Réseau, DDS Unicast & Politiques QoS

## 1. Topologie réseau recommandée

### Option A (Recommandée en TP & soutenance) : Switch Ethernet dédié unique (`192.168.10.0/24`)

Simple, zéro routage NAT, zéro dépendance au Wi-Fi de l'école, un seul port Ethernet requis sur la RPi 4 :

```text
   [PC Windows MATLAB]               [Switch Ethernet L2]               [Raspberry Pi 4]
    Ethernet I219-V       <------->     (non managé)        <------->        eth0
    192.168.10.10/24                         |                          192.168.10.2/24
    Profil : Privé                           |
                                             v
                                     [Robot ROS 1 Ned]
                                     192.168.10.50/24
                                     hostname: niryo-ned
```

### Option B (Si le robot reste sur un autre sous-réseau / Wi-Fi) : Double interface sur la RPi 4

- `eth0` (RPi 4 ↔ PC Windows en câble droit) : `192.168.10.2/24` ↔ `192.168.10.10/24` (flux ROS 2 DDS).
- `eth1` (adaptateur USB-Ethernet) ou `wlan0` (RPi 4 ↔ Robot ROS 1) : `192.168.20.2/24` ↔ `192.168.20.50/24` (flux ROS 1 XMLRPC/TCPROS).

> **Important :** dans les deux cas, `.env` centralise `RPI_IP`, `WINDOWS_ETH_IP`, `ROBOT_IP`, `ROBOT_HOSTNAME`, `ROS_MASTER_URI` et `ROS_IP`.

---

## 2. Résolution de noms ROS 1 (`/etc/hosts`)

En ROS 1, le master (`roscore`) retourne aux abonnés l'URI des nœuds sous forme de **hostname** (ex. `http://niryo-ned:41235/`). Si la RPi 4 ne sait pas résoudre ce hostname :
- `rostopic list` fonctionne (interroge directement `ROS_MASTER_URI` par IP) ;
- `rostopic echo /joint_states` et `ros1_bridge` **échouent silencieusement** (impossible d'ouvrir la socket TCPROS vers le nœud éditeur).

**Règles obligatoires :**
1. Sur la RPi 4, ajouter `<ROBOT_IP> <ROBOT_HOSTNAME>` dans `/etc/hosts` (et/ou via `extra_hosts:` dans `docker-compose.yml`, voir `rpi_bridge/config/hosts.example`).
2. Exporter `ROS_IP=<IP_RPI_VERS_ROBOT>` dans le conteneur `ros1_bridge` afin que le robot ROS 1 puisse rappeler la passerelle par IP sans dépendre d'un DNS.

---

## 3. Justification du profil XML Fast DDS Unicast (Windows + RPi 4)

### Problèmes observés lors de l'audit Windows (Phase 1)

1. **Multi-interfaces actives :** `Wi-Fi` (`192.168.3.8`), `vEthernet (WSL)` (`172.24.240.1`), `VirtualBox Ethernet 4` (`192.168.56.1`) et `Ethernet` (`I219-V`). Sans liste blanche, Fast DDS diffuse ses paquets SPDP sur des interfaces virtuelles injoignables par la RPi 4.
2. **Pare-feu Windows Defender actif** (et Wi-Fi en profil `Public`) : le multicast UDP (`239.255.0.1`) est bloqué par défaut.
3. **Transport SHM (Shared Memory) par défaut :** Fast DDS active SHM + UDPv4 en built-in ; sur une topologie distribuée Windows ↔ Linux, désactiver les transports built-in et déclarer explicitement un transport `UDPv4` Unicast évite les tentatives SHM inutiles et les blocages sur interfaces non routées.

### Variable d'environnement critique (vérifiée dans `fastrtps-2.14.dll`)

MATLAB R2026b embarque **Fast-DDS 2.14.5** (`rmw_fastrtps_cpp`). La bibliothèque binaire lit :
- **`FASTRTPS_DEFAULT_PROFILES_FILE`** (actif) ;
- `FASTDDS_DEFAULT_PROFILES_FILE` est **ignorée** par Fast-DDS 2.14 (introduite uniquement en Fast-DDS 3.x).

### Ports UDP DDS pour `ROS_DOMAIN_ID = 42`

Formule RTPS standard (`PB=7400`, `DG=250`, `PG=2`, `d0=0`, `d1=10`, `d2=1`, `d3=11`) :
- Port discovery unicast/multicast de base : `7400 + 250 * 42 = 17900`.
- Plage à autoriser dans le pare-feu Windows (profil **Privé** sur l'interface Ethernet vers la RPi 4) : **UDP `17900–17960`** (ou règle ciblée sur l'IP distante `192.168.10.2`).

```powershell
# Exemple de règle pare-feu Windows minimale (à exécuter en Administrateur uniquement si nécessaire)
New-NetFirewallRule -DisplayName "ROS2-Gateway-DDS-RPi4" `
  -Direction Inbound -Protocol UDP -RemoteAddress 192.168.10.2 `
  -LocalPort 17900-17960 -Profile Private -Action Allow
```

---

## 4. Matrice d'alignement QoS (ROS 1 ↔ `parameter_bridge` ↔ MATLAB)

| Topic | Sens | Type ROS 2 | Reliability | Durability | History / Depth | Justification |
| --- | --- | --- | --- | --- | --- | --- |
| `/joint_states` | ROS 1 → ROS 2 | `sensor_msgs/msg/JointState` | `reliable` | `volatile` | `keep_last` / `10` | Compatible avec le défaut MATLAB `ros2subscriber` (`reliable`) tout en limitant la file |
| `/tf` | ROS 1 → ROS 2 | `tf2_msgs/msg/TFMessage` | `reliable` | `volatile` | `keep_last` / `20` | Flux continu des transformations dynamiques |
| `/tf_static` | ROS 1 → ROS 2 | `tf2_msgs/msg/TFMessage` | `reliable` | **`transient_local`** | `keep_last` / `10` | **Indispensable** : un client MATLAB qui démarre après le robot doit recevoir les repères statiques |
| `/niryo_robot_follow_joint_trajectory_controller/command` | ROS 2 → ROS 1 | `trajectory_msgs/msg/JointTrajectory` | **`reliable`** | `volatile` | `keep_last` / `5` | Aucune perte tolérée sur une consigne de mouvement |
| `/gateway/heartbeat` | Bidirectionnel | `std_msgs/msg/Header` | `best_effort` | `volatile` | `keep_last` / `5` | Détection rapide de coupure sans retransmission trompeuse |
| `/gateway/ned/status_json` (Couche 2) | RPi → MATLAB | `std_msgs/msg/String` | `reliable` | `transient_local` | `keep_last` / `1` | Dernier statut Ned toujours disponible à la connexion |

> **Règle d'or DDS (Request vs Offered) :** si le publisher `ros1_bridge` offre `best_effort` et le subscriber MATLAB demande `reliable`, **aucun message ne passe** même si le topic apparaît dans `ros2("topic", "list")`. Toujours aligner explicitement les deux côtés.
