#!/usr/bin/env bash
# ==============================================================================
# healthcheck.sh — Contrôle opérationnel de la passerelle sur Raspberry Pi 4
# Vérifie : état des conteneurs, topics ROS 2 actifs, état Watchdog, CPU/RAM,
# espace microSD 16 Go. Retourne 0 si sain, 1 si une anomalie critique existe.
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

RUNNING_CONTAINERS=()
for cname in ros1_ros2_bridge gateway_watchdog; do
  STATUS=$(docker inspect -f '{{.State.Status}}' "${cname}" 2>/dev/null || echo "absent")
  if [ "${STATUS}" = "running" ]; then
    echo "[PASS] ${cname} : running"
    RUNNING_CONTAINERS+=("${cname}")
  else
    echo "[FAIL] ${cname} : ${STATUS}"
    EXIT_CODE=1
  fi
done

# Façade optionnelle (Couche 2)
FACADE_STATUS=$(docker inspect -f '{{.State.Status}}' gateway_ned_facade 2>/dev/null || echo "non activée")
echo "[INFO] gateway_ned_facade (Couche 2) : ${FACADE_STATUS}"
if [ "${FACADE_STATUS}" = "running" ]; then
  RUNNING_CONTAINERS+=("gateway_ned_facade")
fi

echo ""
echo "--- 2. Topics ROS 2 & état Watchdog ---"
FASTDDS_ENV_SNIPPET='if [ -f /tmp/fastdds_rpi_runtime.xml ]; then export FASTRTPS_DEFAULT_PROFILES_FILE=/tmp/fastdds_rpi_runtime.xml FASTDDS_DEFAULT_PROFILES_FILE=/tmp/fastdds_rpi_runtime.xml; fi'

if docker inspect -f '{{.State.Running}}' ros1_ros2_bridge 2>/dev/null | grep -q true; then
  TOPICS=$(docker exec ros1_ros2_bridge bash -c "${FASTDDS_ENV_SNIPPET}; source /opt/ros/jazzy/setup.bash && timeout 6 ros2 topic list --no-daemon --spin-time 2.5" 2>/dev/null || true)
  echo "${TOPICS}"
  if echo "${TOPICS}" | grep -qx "/joint_states"; then
    echo "[PASS] Topic /joint_states visible côté ROS 2."
  else
    echo "[WARN] Topic /joint_states non encore détecté côté ROS 2."
  fi
fi

if docker inspect -f '{{.State.Running}}' gateway_watchdog 2>/dev/null | grep -q true; then
  WD_STATE=$(docker exec gateway_watchdog bash -c \
    "${FASTDDS_ENV_SNIPPET}; source /opt/ros/jazzy/setup.bash && timeout 6 ros2 topic echo --no-daemon --once --full-length --field data --qos-reliability reliable --qos-durability transient_local /gateway/watchdog_state std_msgs/msg/String 2>/dev/null" || true)
  if [ -n "${WD_STATE}" ]; then
    WD_LINE=$(printf '%s\n' "${WD_STATE}" | awk 'NR==1 {first=$0} /data:/ {print; found=1; exit} END {if (!found && first != "") print first}')
    echo "État Watchdog : ${WD_LINE}"
    if printf '%s\n' "${WD_STATE}" | grep -Eq '\\?"state\\?"[[:space:]]*:[[:space:]]*\\?"(FAILSAFE|DEGRADED)\\?"'; then
      echo "[WARN] Watchdog en état dégradé ou fail-safe (FAILSAFE/DEGRADED) !"
    elif printf '%s\n' "${WD_STATE}" | grep -Eq '\\?"state\\?"[[:space:]]*:[[:space:]]*\\?"OK\\?"'; then
      echo "[PASS] Watchdog nominal (OK)."
    elif printf '%s\n' "${WD_STATE}" | grep -Eq '\\?"state\\?"[[:space:]]*:[[:space:]]*\\?"INIT\\?"'; then
      echo "[INFO] Watchdog en initialisation (INIT)."
    else
      echo "[WARN] Sortie Watchdog inattendue ou incomplète."
    fi
  else
    echo "[WARN] Aucun message /gateway/watchdog_state lu en 6 s."
  fi
fi

echo ""
echo "--- 3. Consommation CPU & RAM ---"
if [ "${#RUNNING_CONTAINERS[@]}" -gt 0 ]; then
  docker stats --no-stream --format "table {{.Name}}\t{{.CPUPerc}}\t{{.MemUsage}}\t{{.MemPerc}}" \
    "${RUNNING_CONTAINERS[@]}" 2>/dev/null || true
fi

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
