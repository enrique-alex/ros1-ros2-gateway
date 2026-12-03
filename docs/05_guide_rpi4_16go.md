# 05 — Guide Raspberry Pi 4 (Ubuntu Server 64-bit ARM64, microSD 16 Go)

Ce guide garantit une installation **headless**, **reproductible**, **sans compilation locale** et **protégée contre la saturation/usure de la microSD 16 Go**.

---

## 1. Flash de la carte microSD 16 Go (depuis Windows)

1. Ouvrir **Raspberry Pi Imager** et choisir :
   - **Device :** Raspberry Pi 4
   - **OS :** **Ubuntu Server 24.04 LTS (64-bit)** *(jamais Desktop !)*
   - **Storage :** microSD 16 Go
2. Dans **OS Customisation** :
   - Hostname : `rpi4-gateway`
   - Utilisateur : `ubuntu`
   - SSH : activer **Allow public-key authentication only** et coller votre clé publique Windows (`~/.ssh/id_ed25519.pub`, générée via `ssh-keygen -t ed25519`).
   - Fuseau horaire : `Europe/Paris`.
3. Insérer la carte, brancher une alimentation **officielle 5 V / 3 A** et le câble Ethernet.

---

## 2. Premier audit matériel (OBLIGATOIRE avant toute installation)

Depuis PowerShell Windows, transférer le dossier `rpi_bridge/` puis lancer l'audit :

```powershell
.\rpi_bridge\scripts\deploy_from_windows.ps1 -RpiHost <IP_RPI> -RpiUser ubuntu
ssh ubuntu@<IP_RPI> "bash ~/ros1-ros2-gateway/rpi_bridge/scripts/audit_rpi.sh"
```

Points vérifiés par `audit_rpi.sh` :
- Modèle exact RPi 4 et **quantité réelle de RAM** (2, 4 ou 8 Go) ;
- État alimentation / température (`throttled=0x0` impératif, sinon changer d'alimentation !) ;
- Espace disque disponible sur `/` (doit être > 11 Go juste après le flash).

---

## 3. Provisioning automatisé (Docker + zram + plafonnement logs)

```bash
ssh ubuntu@<IP_RPI> "sudo bash ~/ros1-ros2-gateway/rpi_bridge/scripts/setup_rpi.sh"
```

Ce que `setup_rpi.sh` configure proprement :
1. Installation minimale de **Docker Engine** et `docker-compose-plugin` (dépôt officiel Docker).
2. Configuration globale `/etc/docker/daemon.json` :
   - `log-driver: "json-file"`, `max-size: "10m"`, `max-file: "3"` ;
   - `live-restore: true`.
3. Plafonnement de **`systemd-journald`** (`/etc/systemd/journald.conf.d/99-rpi4-16gb-limit.conf`) à `SystemMaxUse=50M` et `MaxRetentionSec=7day`.
4. Installation de **`linux-modules-extra-raspi`** (fournit le module noyau `zram` sur Ubuntu 24.04 Raspberry Pi) + **`zram-tools`** (swap compressé en RAM, suppression de `/swapfile` uniquement une fois `zram` actif ; si un `sudo reboot` est requis après l'installation du module noyau, le script l'indique explicitement).
5. Suppression du cache `apt` après installation (`apt-get clean && apt-get autoremove -y`).

---

## 4. Configuration réseau statique & `/etc/hosts`

### IP statique Ethernet (Netplan, exemple Option A `192.168.10.2/24`)

Créer `/etc/netplan/99-gateway.yaml` sur la RPi 4 :

```yaml
network:
  version: 2
  ethernets:
    eth0:
      dhcp4: false
      addresses: [192.168.10.2/24]
```

Appliquer avec `sudo netplan try` puis `sudo netplan apply`.

### Résolution hostname du robot ROS 1

Adapter `rpi_bridge/config/hosts.example` et ajouter la ligne du robot dans `/etc/hosts` sur la RPi 4 :

```text
192.168.10.50   niryo-ned
```

---

## 5. Lancement et contrôle de la passerelle

```bash
cd ~/ros1-ros2-gateway

# Copier et adapter la configuration unique à la racine du dépôt (jamais commitée sur Git)
cp .env.example .env
nano .env

# Télécharger l'image ARM64 pré-compilée (ZERO colcon sur la Pi !)
docker compose --env-file .env -f rpi_bridge/docker/docker-compose.yml pull

# Mode 100 % générique (Couche 1 + Watchdog ; --env-file .env interpole aussi extra_hosts & image)
docker compose --env-file .env -f rpi_bridge/docker/docker-compose.yml up -d

# Mode avec façade optionnelle Niryo Ned (Couche 1 + Couche 2 + Watchdog)
docker compose --env-file .env -f rpi_bridge/docker/docker-compose.yml --profile ned up -d

# Contrôle complet (bridge, topics, Watchdog, CPU/RAM, espace SD libre)
bash rpi_bridge/scripts/healthcheck.sh
```

## 6. Hygiène microSD 16 Go (règles d'or)

- **Jamais** de `docker build` / `colcon build` sur la RPi 4.
- **Jamais** de `ros2 bag record` / `rosbag record` sur la RPi 4 (enregistrer sur le PC Windows).
- Après chaque mise à jour d'image : `docker image prune -f` pour récupérer ~1,3 Go immédiatement.
- Surveiller `df -h /` via `healthcheck.sh` : alerte jaune sous 30 % libre, alerte rouge sous 20 % libre.
