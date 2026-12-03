#!/usr/bin/env bash
set -euo pipefail

# Charger les environnements ROS 1 (ROS One), ROS 2 Jazzy et l'overlay ros1_bridge
set +u
source /opt/ros/one/setup.bash
source /opt/ros/jazzy/setup.bash
if [ -f /opt/bridge_ws/install/local_setup.bash ]; then
  source /opt/bridge_ws/install/local_setup.bash
fi
set -u

MODE="${1:-bridge}"
BRIDGE_CONFIG_FILE="${BRIDGE_CONFIG_FILE:-/config/bridge_topics.yaml}"
MASTER_WAIT_SEC="${ROS_MASTER_WAIT_SEC:-30}"

wait_for_ros1_master() {
  local elapsed=0
  echo "[gateway] En attente du ROS 1 Master (${ROS_MASTER_URI:-non défini})..."
  until rostopic list >/dev/null 2>&1; do
    elapsed=$((elapsed + 1))
    if [ "${elapsed}" -ge "${MASTER_WAIT_SEC}" ]; then
      echo "[gateway][WARN] ROS 1 Master injoignable après ${MASTER_WAIT_SEC}s (${ROS_MASTER_URI:-non défini})." >&2
      return 1
    fi
    sleep 1
  done
  echo "[gateway] ROS 1 Master joignable."
  return 0
}

case "${MODE}" in
  bridge)
    echo "[gateway] Démarrage Couche 1 : ros1_bridge (parameter_bridge)"
    echo "[gateway] ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42} | RMW=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
    echo "[gateway] FASTDDS XML=${FASTRTPS_DEFAULT_PROFILES_FILE:-<défaut>}"

    wait_for_ros1_master || exit 1

    if [ ! -f "${BRIDGE_CONFIG_FILE}" ]; then
      echo "[gateway][ERROR] Fichier liste blanche introuvable : ${BRIDGE_CONFIG_FILE}" >&2
      exit 1
    fi

    echo "[gateway] Chargement de la liste blanche YAML sur le Parameter Server ROS 1 : ${BRIDGE_CONFIG_FILE}"
    rosparam load "${BRIDGE_CONFIG_FILE}"

    exec ros2 run ros1_bridge parameter_bridge
    ;;

  watchdog)
    echo "[gateway] Démarrage Watchdog réseau & fail-safe"
    exec python3 /opt/gateway/facade_nodes/watchdog/network_watchdog.py
    ;;

  ned_facade)
    echo "[gateway] Démarrage Couche 2 (optionnelle) : Façade Niryo Ned"
    wait_for_ros1_master || exit 1
    exec python3 /opt/gateway/facade_nodes/niryo_ned/ned_facade_node.py
    ;;

  *)
    exec "$@"
    ;;
esac
