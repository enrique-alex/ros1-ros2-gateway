#!/usr/bin/env bash
# ==============================================================================
# setup_rpi.sh — Provisioning idempotent Raspberry Pi 4 (Ubuntu Server 24.04 ARM64)
# Contrainte microSD 16 Go :
#   1. Installe Docker Engine + Compose plugin (sans GUI ni outils superflus)
#   2. Configure rotation stricte des logs Docker (max-size 10m, max-file 3)
#   3. Plafonne systemd-journald à 50 Mo
#   4. Installe linux-modules-extra-raspi (module noyau zram requis sur Ubuntu
#      24.04 RPi) + zram-tools, et ne supprime /swapfile qu'une fois zram actif
#   5. Nettoie les caches APT pour préserver l'espace disque
# ==============================================================================
set -euo pipefail

if [ "$(id -u)" -ne 0 ]; then
  echo "[ERROR] Exécuter avec sudo : sudo bash $0" >&2
  exit 1
fi

TARGET_USER="${SUDO_USER:-ubuntu}"
KERNEL_REL="$(uname -r)"
EXTRA_PKGS=(ca-certificates curl gnupg lsb-release zram-tools)

echo "[1/5] Mise à jour minimale APT & utilitaires (${EXTRA_PKGS[*]})..."
export DEBIAN_FRONTEND=noninteractive
apt-get update
# Sur Ubuntu Server 24.04 Raspberry Pi, le module noyau zram est dans linux-modules-extra-<kernel>
if echo "${KERNEL_REL}" | grep -q "raspi"; then
  if apt-cache show "linux-modules-extra-${KERNEL_REL}" >/dev/null 2>&1; then
    EXTRA_PKGS+=("linux-modules-extra-${KERNEL_REL}")
  elif apt-cache show "linux-modules-extra-raspi" >/dev/null 2>&1; then
    EXTRA_PKGS+=("linux-modules-extra-raspi")
  fi
fi
apt-get install -y --no-install-recommends "${EXTRA_PKGS[@]}"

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

cat <<'EOF' > /etc/default/zramswap
ALGO=lz4
PERCENT=50
PRIORITY=100
EOF
systemctl enable zramswap

ZRAM_ACTIVE=0
if modprobe zram 2>/dev/null && systemctl restart zramswap 2>/dev/null && swapon --show 2>/dev/null | grep -q zram; then
  ZRAM_ACTIVE=1
  echo "[PASS] zram actif en RAM compressée (LZ4, 50 % RAM)."
else
  echo "[WARN] Module noyau zram indisponible dans la session courante (fréquent avant redémarrage après installation de linux-modules-extra-raspi)."
  echo "       Redémarrer la RPi 4 ('sudo reboot') puis vérifier avec 'swapon --show' et 'bash audit_rpi.sh'."
fi

# Ne désactiver/supprimer /swapfile sur microSD qu'une fois zram réellement actif
# (évite de laisser une RPi 4 2 Go avec 0 swap avant le reboot !)
if [ "${ZRAM_ACTIVE}" -eq 1 ] && [ -f /swapfile ]; then
  swapoff /swapfile || true
  sed -i '/\/swapfile/d' /etc/fstab || true
  rm -f /swapfile
  echo "[PASS] Ancien /swapfile microSD supprimé."
elif [ -f /swapfile ]; then
  echo "[INFO] /swapfile conservé temporairement jusqu'à confirmation de zram après reboot."
fi

echo "[5/5] Nettoyage caches APT..."
apt-get autoremove -y
apt-get clean
rm -rf /var/lib/apt/lists/*

echo ""
echo "[OK] Provisioning RPi 4 16 Go terminé."
echo "     Reconnecter la session SSH pour activer le groupe 'docker' pour ${TARGET_USER}."
if [ "${ZRAM_ACTIVE}" -eq 0 ]; then
  echo "     ACTION REQUISE : exécuter 'sudo reboot' pour charger le module noyau zram."
fi
df -h /
swapon --show || true
