#!/usr/bin/env bash
# ==============================================================================
# audit_rpi.sh — Audit matériel & stockage au premier boot de la Raspberry Pi 4
# Vérifie : modèle exact, RAM réelle (2/4/8 Go), throttling/alim, espace libre
# sur microSD 16 Go, zram/swap, Docker et configuration réseau.
# ==============================================================================
set -euo pipefail

echo "==================================================================="
echo "  AUDIT MATÉRIEL & MICROSD 16 Go — RASPBERRY PI 4 (ros1-ros2-gateway)"
echo "==================================================================="
date

echo ""
echo "--- 1. Modèle & Architecture ---"
if [ -r /proc/device-tree/model ]; then
  tr -d '\0' < /proc/device-tree/model
  echo ""
else
  echo "(non-RPi ou /proc/device-tree/model indisponible)"
fi
uname -a
if [ -r /etc/os-release ]; then
  grep -E '^(PRETTY_NAME|VERSION_CODENAME)=' /etc/os-release || true
fi

echo ""
echo "--- 2. RAM réelle & Swap / ZRAM ---"
free -h
MEM_MB=$(awk '/^MemTotal:/ {printf "%d", $2/1024}' /proc/meminfo)
echo "RAM totale détectée : ${MEM_MB} Mo"
if [ "${MEM_MB}" -lt 2500 ]; then
  echo "[WARN] RPi 4 modèle 2 Go détecté -> zram + mem_limit stricts OBLIGATOIRES !"
elif [ "${MEM_MB}" -lt 4500 ]; then
  echo "[PASS] RPi 4 modèle 4 Go détecté -> confortable avec zram actif."
else
  echo "[PASS] RPi 4 modèle 8 Go détecté -> très confortable."
fi
echo "Devices swap actifs :"
swapon --show || echo "(aucun swap actif)"
if swapon --show 2>/dev/null | grep -q '/swap'; then
  echo "[WARN] Un swapfile sur carte microSD est actif -> le remplacer par zram via setup_rpi.sh !"
fi

echo ""
echo "--- 3. Espace disque microSD (Objectif : >= 6 Go libres) ---"
df -h /
AVAIL_KB=$(df --output=avail / | tail -n 1 | tr -d ' ')
AVAIL_GB=$(awk -v kb="${AVAIL_KB}" 'BEGIN {printf "%.2f", kb/1048576}')
echo "Espace libre sur / : ${AVAIL_GB} Gio"
if [ "${AVAIL_KB}" -lt 4194304 ]; then
  echo "[FAIL] Moins de 4 Gio libres sur la carte microSD !"
elif [ "${AVAIL_KB}" -lt 6291456 ]; then
  echo "[WARN] Moins de 6 Gio libres sur la carte microSD (marge réduite)."
else
  echo "[PASS] Marge stockage microSD saine (>= 6 Gio libres)."
fi

echo ""
echo "--- 4. Alimentation, Throttling & Température ---"
if command -v vcgencmd >/dev/null 2>&1; then
  THROTTLED=$(vcgencmd get_throttled || true)
  TEMP=$(vcgencmd measure_temp || true)
  echo "Température : ${TEMP}"
  echo "Throttling  : ${THROTTLED}"
  if echo "${THROTTLED}" | grep -qv '0x0$'; then
    echo "[FAIL] Sous-alimentation ou throttling thermique détecté ! Vérifier l'alim 5V/3A USB-C."
  else
    echo "[PASS] Alimentation et thermique nominales (0x0)."
  fi
else
  if [ -r /sys/class/thermal/thermal_zone0/temp ]; then
    TEMP_C=$(awk '{printf "%.1f", $1/1000}' /sys/class/thermal/thermal_zone0/temp)
    echo "Température CPU : ${TEMP_C} °C (vcgencmd non installé)"
  fi
fi

echo ""
echo "--- 5. Réseau & /etc/hosts ---"
ip -brief addr show || ifconfig -a || true
echo "--- /etc/hosts ---"
grep -vE '^(#|$)' /etc/hosts || true

echo ""
echo "--- 6. Docker ---"
if command -v docker >/dev/null 2>&1; then
  docker --version
  docker compose version || true
  docker system df || true
else
  echo "[INFO] Docker non encore installé (exécuter sudo bash setup_rpi.sh)."
fi

echo ""
echo "Audit terminé."
