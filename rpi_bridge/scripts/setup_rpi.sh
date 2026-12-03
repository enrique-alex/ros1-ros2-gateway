#!/usr/bin/env bash
# ==============================================================================
# setup_rpi.sh — Provisioning idempotent Raspberry Pi 4 (Ubuntu Server 24.04 ARM64)
# Contrainte microSD 16 Go :
#   1. Installe Docker Engine + Compose plugin (sans GUI ni outils superflus)
#   2. Configure rotation stricte des logs Docker (max-size 10m, max-file 3)
#   3. Plafonne systemd-journald à 50 Mo
#   4. Configure zram-tools (swap compressé en RAM) et désactive tout swapfile SD
#   5. Nettoie les caches APT pour préserver l'espace disque
# ==============================================================================
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
  echo "[ERROR] Exécuter avec sudo : sudo bash $0" >&2
  exit 1
fi

TARGET_USER="${SUDO_USER:-ubuntu}"

echo "[1/5] Mise à jour minimale APT & utilitaires..."
export DEBIAN_FRONTEND=noninteractive
apt-get update
apt-get install -y --no-install-recommends \
  ca-certificates \
  curl \
  gnupg \
  lsb-release \
  zram-tools

echo "[2/5] Installation de Docker Engine (dépôt officiel)..."
if ! command -v docker >/dev/null 2>&1; then
  install -m 0755 -d /etc/apt/keyrings
  curl -fsSL https://download.docker.com/linux/ubuntu/gpg -o /etc/apt/keyrings/docker.asc
  chmod a+r /etc/apt/keyrings/docker.asc
  CODENAME="$(. /etc/os-release && echo "${VERSION_CODENAME}")"
  echo \
    "deb [arch=$(dpkg --print-architecture) signed-by=/etc/apt/keyrings/docker.asc] https://download.docker.com/linux/ubuntu ${CODENAME} stable" \
    > /etc/apt/sources.list.d/docker.list
  apt-get update
  apt-get install -y --no-install-recommends \
    docker-ce \
    docker-ce-cli \
    containerd.io \
    docker-compose-plugin
else
  echo "[INFO] Docker déjà installé ($(docker --version))."
fi

if id -u "${TARGET_USER}" >/dev/null 2>&1; then
  usermod -aG docker "${TARGET_USER}"
fi

echo "[3/5] Configuration rotation stricte des logs Docker (/etc/docker/daemon.json)..."
mkdir -p /etc/docker
cat <<'EOF' > /etc/docker/daemon.json
{
  "log-driver": "json-file",
  "log-opts": {
    "max-size": "10m",
    "max-file": "3"
  },
  "live-restore": true
}
EOF
systemctl enable docker
systemctl restart docker

echo "[4/5] Plafonnement systemd-journald (50 Mo max) & activation zram (zéro swap SD)..."
mkdir -p /etc/systemd/journald.conf.d
cat <<'EOF' > /etc/systemd/journald.conf.d/99-rpi4-16gb-limit.conf
[Journal]
SystemMaxUse=50M
RuntimeMaxUse=20M
MaxRetentionSec=7day
EOF
systemctl restart systemd-journald
journalctl --vacuum-size=50M || true

# Désactiver tout swapfile sur microSD si présent
if [ -f /swapfile ]; then
  swapoff /swapfile || true
  sed -i '/\/swapfile/d' /etc/fstab || true
  rm -f /swapfile
fi

cat <<'EOF' > /etc/default/zramswap
ALGO=lz4
PERCENT=50
PRIORITY=100
EOF
systemctl enable zramswap || true
systemctl restart zramswap || true

echo "[5/5] Nettoyage caches APT..."
apt-get autoremove -y
apt-get clean
rm -rf /var/lib/apt/lists/*

echo ""
echo "[OK] Provisioning RPi 4 16 Go terminé."
echo "     Reconnecter la session SSH pour activer le groupe 'docker' pour ${TARGET_USER}."
df -h /
swapon --show || true
