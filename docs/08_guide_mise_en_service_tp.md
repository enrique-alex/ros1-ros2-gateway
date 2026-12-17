# 08 : Guide de Mise en Service de A à Z (Chez soi vers Salle de TP Polytech Lille)

Ce guide opérationnel rassemble toutes les étapes pour préparer la **Raspberry Pi 4 (microSD 16 Go)** depuis chez soi avec un **partage de connexion smartphone**, configurer le **PC portable Windows (adaptateur USB-C vers Ethernet)**, puis brancher et valider l'ensemble en salle de TP sur le **Niryo Ned 2** via un switch Ethernet dédié.

---

## Matériel requis

- **PC Windows** (MATLAB R2026b avec `ROS Toolbox` et `Robotics System Toolbox`) + **adaptateur USB-C vers Ethernet**.
- **Raspberry Pi 4** + **carte microSD 16 Go** + **adaptateur lecteur microSD** pour le PC + **alimentation officielle USB-C 5 V / 3 A**.
- **Chez soi (Phases 1 et 2) :** un smartphone en **partage de connexion Wi-Fi** (pour installer Docker, `zram` et télécharger l'image ARM64 avant d'aller en salle de TP).
- **En salle de TP (Phases 4 et 5) :** le bras **Niryo Ned 2**, un **switch Ethernet** (non managé) et **3 câbles RJ45**.

---

## Phase 1 : Flasher la carte microSD 16 Go (chez soi, RPi 4 débranchée)

**Branchement :** la Raspberry Pi 4 reste **éteinte et débranchée** pendant toute cette phase. Seule la carte microSD 16 Go est branchée au PC Windows (via le lecteur de carte SD ou un adaptateur USB).

1. Ouvrir **Raspberry Pi Imager** sur Windows.
2. Choisir :
   - **Appareil :** `Raspberry Pi 4`
   - **Système d'exploitation :** `Other general-purpose OS > Ubuntu > Ubuntu Server 24.04 LTS (64-bit)` (ne jamais choisir la version Desktop sur une carte 16 Go).
   - **Stockage :** la carte microSD 16 Go.
3. Cliquer sur **Modifier les réglages (OS Customisation)** :
   - **Nom d'hôte :** `rpi4-gateway`
   - **Utilisateur :** `ubuntu` (avec mot de passe, ou clé publique SSH).
   - **Wi-Fi (partage de connexion smartphone) :** activer la configuration réseau sans fil, saisir le **SSID exact** du partage de connexion, son **mot de passe**, et le **pays Wi-Fi : `FR`**.
     - *Conseil pratique :* renommer temporairement le partage de connexion avec un nom ASCII simple sans apostrophe ni accent (ex. `HotspotRPi`), et activer la bande **2,4 GHz** (« Maximiser la compatibilité » sur iPhone) afin que la RPi 4 s'y connecte immédiatement au premier démarrage.
   - **Services > SSH :** activer SSH. Pour la connexion sans mot de passe, générer une clé dans PowerShell (`ssh-keygen -t ed25519`) et coller le contenu de `C:\Users\<utilisateur>\.ssh\id_ed25519.pub`.
   - **Paramètres régionaux :** fuseau horaire `Europe/Paris`.
4. Lancer l'écriture, puis éjecter proprement la microSD du PC.

---

## Phase 2 : Installer Docker, `zram` et télécharger l'image ARM64 (chez soi, via partage de connexion)

**Branchement :** insérer la carte microSD dans la Raspberry Pi 4, activer le partage de connexion sur le smartphone, connecter aussi le PC Windows sur ce même partage de connexion, puis brancher l'alimentation 5 V / 3 A sur la RPi 4. Aucun écran ni clavier n'est nécessaire sur la Pi.

Attendre environ 90 secondes pour le premier démarrage d'Ubuntu Server.

### 2.1 Trouver l'IP de la RPi 4 sur le partage de connexion

Depuis PowerShell sur le PC Windows :

```powershell
ping rpi4-gateway.local
```

Si `.local` ne répond pas, relever l'IP attribuée à `rpi4-gateway` dans la liste des appareils connectés du smartphone (souvent `172.20.10.x` sur iPhone ou `192.168.43.x` / `192.168.x.x` sur Android).

### 2.2 Transférer `rpi_bridge/` et exécuter l'audit matériel

Remplacer `<IP_HOTSPOT_RPI>` par l'IP relevée à l'étape précédente :

```powershell
cd C:\Projets\ros1-ros2-gateway
.\rpi_bridge\scripts\deploy_from_windows.ps1 -RpiHost <IP_HOTSPOT_RPI> -RpiUser ubuntu
ssh ubuntu@<IP_HOTSPOT_RPI> "bash ~/ros1-ros2-gateway/rpi_bridge/scripts/audit_rpi.sh"
```

Points à confirmer dans la sortie d'`audit_rpi.sh` :
- RAM réelle détectée (2, 4 ou 8 Go) ;
- `throttled=0x0` (si différent de `0x0`, changer le câble ou l'alimentation USB-C) ;
- espace libre sur `/` supérieur à `11 Gio`.

### 2.3 Provisionner Docker, `zram` et la protection microSD 16 Go

```powershell
ssh ubuntu@<IP_HOTSPOT_RPI> "sudo bash ~/ros1-ros2-gateway/rpi_bridge/scripts/setup_rpi.sh"
```

Ce script installe Docker Engine + Compose, plafonne les logs Docker (`10m x 3`) et `journald` (`50 Mo`), active `zram` en RAM (zéro swapfile sur microSD) et purge les caches APT.

Si le script indique qu'un redémarrage est requis pour charger le module noyau `zram` :

```powershell
ssh ubuntu@<IP_HOTSPOT_RPI> "sudo reboot"
```

Attendre environ 45 secondes, puis confirmer que `zram` et Docker sont actifs :

```powershell
ssh ubuntu@<IP_HOTSPOT_RPI> "swapon --show && docker --version"
```

Attendu : présence de `/dev/zram0` (et absence de `/swapfile`).

### 2.4 Pré-télécharger l'image Docker ARM64 pendant que la Pi a Internet

Ouvrir une session SSH sur la RPi 4 :

```powershell
ssh ubuntu@<IP_HOTSPOT_RPI>
```

Puis sur la RPi 4 :

```bash
cd ~/ros1-ros2-gateway
cp .env.example .env
docker compose --env-file .env -f rpi_bridge/docker/docker-compose.yml pull
```

*Note :* si l'image `ghcr.io/enrique-alex/ros1-ros2-gateway:arm64-latest` est privée, exécuter une seule fois `docker login ghcr.io -u <pseudo_github>` (avec un Personal Access Token ayant la permission `read:packages`) avant la commande `pull`.

Vérifier l'espace libre restant sur la carte SD après téléchargement (`df -h /` : doit rester `>= 6 Go` libres).

### 2.5 Configurer l'IP statique Ethernet (`eth0`) pour la salle de TP

Toujours sur la RPi 4, ajouter une configuration Netplan dédiée au port Ethernet `eth0` (elle n'altère pas la connexion Wi-Fi `wlan0` du partage de connexion) :

```bash
sudo tee /etc/netplan/99-gateway.yaml > /dev/null <<'EOF'
network:
  version: 2
  ethernets:
    eth0:
      dhcp4: false
      addresses: [192.168.10.2/24]
      optional: true
EOF
sudo chmod 600 /etc/netplan/99-gateway.yaml
sudo netplan apply
```

L'option `optional: true` évite que la RPi 4 attende 2 minutes au démarrage si aucun câble Ethernet n'est branché.

Une fois terminé, éteindre proprement la RPi 4 avant de débrancher l'alimentation :

```bash
sudo poweroff
```

---

## Phase 3 : Configurer le PC Windows (adaptateur USB-C vers Ethernet)

Cette configuration se fait une seule fois (elle reste enregistrée sur l'adaptateur USB-C / Ethernet).

1. Brancher l'adaptateur USB-C vers Ethernet au PC Windows et le relier au switch (ou directement à la RPi 4 allumée pour tester dès chez soi).
2. Ouvrir **Paramètres Windows > Réseau et Internet > Ethernet** (interface de l'adaptateur USB-C) :
   - **Type de profil réseau :** passer en **Réseau privé**.
   - **Attribution IP > Modifier > Manuel > IPv4 activé :**
     - Adresse IP : `192.168.10.10`
     - Masque de sous-réseau : `255.255.255.0`
     - Passerelle : **laisser vide** (permet de garder le Wi-Fi fonctionnel pour Internet si besoin, sans jamais perturber le réseau Ethernet du robot).
3. Dans **PowerShell en Administrateur**, autoriser les ports UDP Fast DDS Unicast pour `ROS_DOMAIN_ID = 42` (`7400 + 250 * 42 = 17900`) :

```powershell
New-NetFirewallRule -DisplayName "ROS2-Gateway-DDS-RPi4" `
  -Direction Inbound -Protocol UDP -RemoteAddress 192.168.10.2 `
  -LocalPort 17900-17960 -Profile Private -Action Allow
```

4. **Test rapide chez soi (avant la séance de TP) :** brancher un câble Ethernet direct entre l'adaptateur USB-C du PC et la RPi 4 allumée, puis vérifier :

```powershell
ping 192.168.10.2
ssh ubuntu@192.168.10.2 "ip -brief addr show eth0 && docker images"
```

Attendu : `eth0` porte bien `192.168.10.2/24` et l'image `ros1-ros2-gateway:arm64-latest` est déjà présente localement sur la RPi 4.

---

## Phase 4 : Branchement en salle de TP avec le Niryo Ned 2

**Topologie filaire (zéro Wi-Fi d'école) :**

```text
[PC Windows MATLAB]              [Switch Ethernet L2]              [Raspberry Pi 4]
 USB-C / Ethernet    <--------->    (non manage)       <--------->       eth0
 192.168.10.10/24                         |                         192.168.10.2/24
 Profil : Prive                           |
                                          v
                                   [Niryo Ned 2]
                                   Port RJ45 arriere
                                   IP fixe sur 192.168.10.x
```

1. Relier les 3 équipements au switch par 3 câbles RJ45 : PC Windows (adaptateur USB-C/Ethernet), RPi 4 (`eth0`) et **Niryo Ned 2** (port Ethernet RJ45 situé à l'arrière de la base).
2. Relever l'**adresse IP Ethernet** et le **hostname** du Niryo Ned 2 (auprès de l'enseignant ou via son interface).
   - Si le Ned 2 est configuré sur `192.168.10.50/24`, conserver le plan d'adressage par défaut.
   - Si le Ned 2 impose un autre sous-réseau Ethernet (par exemple `169.254.200.200/16` en configuration usine Niryo), adapter simplement l'IP du PC (`169.254.200.10`), `/etc/netplan/99-gateway.yaml` (`169.254.200.2/16`) et `.env` pour placer les 3 appareils dans le même sous-réseau.
3. Ouvrir une session SSH sur la RPi 4 (`ssh ubuntu@192.168.10.2`) et éditer `.env` :

```bash
cd ~/ros1-ros2-gateway
nano .env
```

Renseigner les valeurs réelles du banc :

```ini
ROS_DOMAIN_ID=42
RPI_IP=192.168.10.2
WINDOWS_ETH_IP=192.168.10.10
ROBOT_IP=192.168.10.50
ROBOT_HOSTNAME=niryo-ned
ROS_MASTER_URI=http://192.168.10.50:11311
ROS_IP=192.168.10.2
```

*Rappel technique :* `entrypoint.sh` régénère automatiquement le profil Fast DDS Unicast de la RPi 4 à partir de `RPI_IP` et `WINDOWS_ETH_IP`, et `docker-compose.yml` injecte `ROBOT_HOSTNAME:ROBOT_IP` dans `extra_hosts` des conteneurs. Ajouter également la ligne dans `/etc/hosts` de la Pi pour les tests hors conteneur :

```bash
echo "192.168.10.50 niryo-ned" | sudo tee -a /etc/hosts
```

4. Démarrer la passerelle complète (Couche 1 `ros1_bridge` + Watchdog + Couche 2 façade Niryo Ned 2) :

```bash
docker compose --env-file .env -f rpi_bridge/docker/docker-compose.yml --profile ned up -d
```

---

## Phase 5 : Checklist de validation « Tout est OK » (5 contrôles dans l'ordre)

Ne passer à l'étape suivante que lorsque l'étape courante est verte.

### Contrôle 1 : Lien RPi 4 vers Niryo Ned 2 (ROS 1)

Sur la RPi 4 :

```bash
ping -c 3 192.168.10.50
nc -zv 192.168.10.50 11311
```

- **Attendu :** `0% packet loss` et connexion réussie sur le port `11311` (`roscore` du Ned 2).

### Contrôle 2 : Santé globale de la passerelle sur la RPi 4

Sur la RPi 4 :

```bash
bash ~/ros1-ros2-gateway/rpi_bridge/scripts/healthcheck.sh
```

- **Attendu :**
  - `[PASS] ros1_ros2_bridge : running`
  - `[PASS] gateway_watchdog : running`
  - `[INFO] gateway_ned_facade (Couche 2) : running`
  - `[PASS] Topic /joint_states visible côté ROS 2.`
  - `[PASS] Marge stockage microSD conforme` (`>= 6 Gio` libres).

### Contrôle 3 : Découverte DDS Unicast depuis MATLAB sur le PC Windows

Dans MATLAB R2026b :

```matlab
addpath('C:\Projets\ros1-ros2-gateway\matlab_client');
addpath('C:\Projets\ros1-ros2-gateway\matlab_client\src');
addpath('C:\Projets\ros1-ros2-gateway\matlab_client\config');

setup_ros2_env('Mode', 'rpi', 'RpiIP', '192.168.10.2', 'LocalIP', '192.168.10.10');
ros2('topic', 'list')
```

- **Attendu :** apparition en moins de 3 secondes de `/joint_states`, `/tf`, `/tf_static`, `/gateway/watchdog_state`, `/gateway/heartbeat` et `/gateway/ned/status_json`.

### Contrôle 4 : Lancement de `NedTwin` en mode `LIVE`

```matlab
app = nedtwin.launch('Mode', 'live', 'Model', 'ned2', ...
    'RpiIP', '192.168.10.2', 'LocalIP', '192.168.10.10');
```

- **Attendu :**
  - bannière verte `ÉTAT : NOMINAL` ;
  - 4 cartes vertes dans le synoptique passerelle (`Robot`, `Bridge : WD OK`, `DDS`, `MATLAB`) ;
  - en passant le robot en mode apprentissage (`Apprentissage : ON`, barre supérieure ou onglet `4. Sécurité & Apprent.`) et en le bougeant doucement à la main, le bras Ned 2 3D et les 6 jauges suivent en temps réel.

### Contrôle 5 : Premier mouvement piloté en sécurité

1. Ouvrir l'onglet `2. Commande` (et, si besoin d'ajuster un seuil, `4. Sécurité & Apprent.`).
2. Cocher **`Test à blanc`** (`DryRun`), ajuster une petite cible (ex. `+10 deg` sur `J1`), vérifier le verdict **`SafetyGate`**, cliquer sur `Simuler` puis `Exécuter`.
3. Décocher `Test à blanc`, régler une durée prudente (`4.0 s`), garder la main prête sur le bouton rouge `ARRÊT D'URGENCE` (et l'arrêt matériel du robot), puis cliquer sur `Exécuter`.

---

## Dépannage rapide en salle de TP

| Symptôme | Cause la plus fréquente | Action corrective immédiate |
| --- | --- | --- |
| `ping 192.168.10.2` échoue depuis le PC | Adaptateur USB-C sans IP fixe ou câble débranché | Vérifier `ipconfig` sous PowerShell : l'adaptateur Ethernet doit afficher `192.168.10.10`. |
| `healthcheck.sh` ne voit pas `/joint_states` sur la RPi 4 | `ROBOT_HOSTNAME` dans `.env` différent du hostname annoncé par le Ned 2 | Lancer `docker logs --tail 40 ros1_ros2_bridge` pour lire le hostname réel annoncé par ROS 1, corriger `ROBOT_HOSTNAME` dans `.env` et relancer `docker compose ... up -d`. |
| `ros2('topic', 'list')` reste vide côté MATLAB alors que `healthcheck.sh` est vert | Profil Windows `Public` ou pare-feu bloquant UDP `17900-17960` | Passer l'adaptateur USB-C/Ethernet en **Profil Privé** et vérifier la règle pare-feu de la Phase 3. |
| `NedTwin` affiche `RTT : N/A (écho RPi absent)` mais les 4 cartes sont vertes | Comportement normal tant que `/gateway/heartbeat_echo` n'est pas activé sur la Pi | Aucun blocage : la fréquence, la gigue, les pertes et le watchdog fonctionnent normalement. |
| Coupure réseau ou robot indisponible le jour de la soutenance | Plan B intégré | Basculer `NedTwin` en mode `REPLAY` (session `.mat`/`.csv` enregistrée côté PC) ou `MOCK` sans redémarrer l'application. |
