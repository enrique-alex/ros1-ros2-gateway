#!/usr/bin/env bash
# ==============================================================================
# healthcheck.sh — Contrôle opérationnel de la passerelle sur Raspberry Pi 4
# Vérifie : état des conteneurs, topics ROS 2 actifs, CPU/RAM, espace microSD.
# Retourne 0 si sain, 1 si une anomalie critique est détectée.
# ==============================================================================
set -euo pipefail

EXIT_CODE=0

echo "==================================================================="
echo "  HEALTHCHECK PASSERELLE — ros1-ros2-gateway (Raspberry Pi 4)"
echo "==================================================================="
date

echo ""
echo "--- 1. Conteneurs Docker ---"
if ! command -v docker >/dev/null 2>&1; then
  echo "[FAIL] Docker introuvable."
  exit 1
fi

for cname in ros1_ros2_bridge gateway_watchdog; do
  STATUS=$(docker inspect -f '{{.State.Status}}' "${cname}" 2>/dev/null || echo "absent")
  if [ "${STATUS}" = "running" ]; then
    echo "[PASS] ${cname} : running"
  else
    echo "[FAIL] ${cname} : ${STATUS}"
    EXIT_CODE=1
  fi
done

# Façade optionnelle (Couche 2)
FACADE_STATUS=$(docker inspect -f '{{.State.Status}}' gateway_ned_facade 2>/dev/null || echo "non activée")
echo "[INFO] gateway_ned_facade (Couche 2) : ${FACADE_STATUS}"

echo ""
echo "--- 2. Topics ROS 2 exposés par le bridge ---"
if docker inspect -f '{{.State.Running}}' ros1_ros2_bridge 2>/dev/null | grep -q true; then
  TOPICS=$(docker exec ros1_ros2_bridge bash -c "source /opt/ros/jazzy/setup.bash && ros2 topic list" 2>/dev/null || true)
  echo "${TOPICS}"
  if echo "${TOPICS}" | grep -qx "/joint_states"; then
    echo "[PASS] Topic /joint_states visible côté ROS 2."
  else
    echo "[WARN] Topic /joint_states non encore détecté côté ROS 2."
  fi
fi

echo ""
echo "--- 3. Consommation CPU & RAM ---"
docker stats --no-stream --format "table {{.Name}}\t{{.CPUPerc}}\t{{.MemUsage}}\t{{.MemPerc}}" \
  ros1_ros2_bridge gateway_watchdog 2>/dev/null || true

echo ""
echo "--- 4. Espace disque microSD 16 Go & taille logs Docker ---"
df -h /
USE_PCT=$(df --output=pcent / | tail -n 1 | tr -dc '0-9')
AVAIL_KB=$(df --output=avail / | tail -n 1 | tr -d ' ')
AVAIL_GB=$(awk -v kb="${AVAIL_KB}" 'BEGIN {printf "%.2f", kb/1048576}')
echo "Occupation SD : ${USE_PCT}% (${AVAIL_GB} Gio libres)"
if [ "${USE_PCT}" -ge 80 ] || [ "${AVAIL_KB}" -lt 3145728 ]; then
  echo "[FAIL] Alerte ROUGE microSD (>= 80% ou < 3 Gio libres) ! Exécuter docker image prune -f."
  EXIT_CODE=1
elif [ "${USE_PCT}" -ge 70 ] || [ "${AVAIL_KB}" -lt 6291456 ]; then
  echo "[WARN] Alerte JAUNE microSD (>= 70% ou < 6 Gio libres)."
else
  echo "[PASS] Marge stockage microSD conforme."
fi

echo ""
if [ "${EXIT_CODE}" -eq 0 ]; then
  echo "[OK] Passerelle opérationnelle."
else
  echo "[KO] Anomalie critique détectée (code ${EXIT_CODE})."
fi
exit "${EXIT_CODE}"
