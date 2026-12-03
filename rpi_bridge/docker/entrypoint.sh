#!/usr/bin/env bash
set -euo pipefail

MODE="${1:-bridge}"
BRIDGE_CONFIG_FILE="${BRIDGE_CONFIG_FILE:-/opt/gateway/config/bridge_topics.yaml}"
MASTER_WAIT_SEC="${ROS_MASTER_WAIT_SEC:-30}"

strip_ros2_paths() {
  local var_name="$1"
  local current="${!var_name:-}"
  if [ -z "${current}" ]; then
    return 0
  fi
  local cleaned
  cleaned=$(printf '%s' "${current}" | tr ':' '\n' | grep -vE '^($|/opt/ros/jazzy|/opt/bridge_ws)' | paste -sd ':' - || true)
  if [ -n "${cleaned}" ]; then
    export "${var_name}=${cleaned}"
  else
    unset "${var_name}"
  fi
}

source_ros1_only() {
  set +u
  # Garantir l'absence totale de shadowing Python/bibliothèques/binaires par ROS 2 Jazzy ou bridge_ws
  unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH ROS_VERSION ROS_DISTRO
  strip_ros2_paths PYTHONPATH
  strip_ros2_paths LD_LIBRARY_PATH
  strip_ros2_paths PATH
  strip_ros2_paths CMAKE_PREFIX_PATH
  source /opt/ros/one/setup.bash
  set -u
}

source_ros2_only() {
  set +u
  source /opt/ros/jazzy/setup.bash
  set -u
}

source_bridge_dual() {
  set +u
  unset ROS_DISTRO ROS_VERSION
  source /opt/ros/one/setup.bash
  source /opt/ros/jazzy/setup.bash
  if [ -f /opt/bridge_ws/install/local_setup.bash ]; then
    source /opt/bridge_ws/install/local_setup.bash
  fi
  set -u
}

configure_fastdds_profile() {
  local base_xml="${FASTRTPS_DEFAULT_PROFILES_FILE:-}"
  if [ -z "${base_xml}" ] || [ ! -f "${base_xml}" ]; then
    return 0
  fi

  local rpi_ip="${RPI_IP:-}"
  local win_ip="${WINDOWS_ETH_IP:-}"
  local runtime_xml="/tmp/fastdds_rpi_runtime.xml"
  # Si aucune surcharge IP n'est demandée ou si les IP correspondent déjà au modèle, conserver le fichier tel quel
  if [ -z "${rpi_ip}" ] && [ -z "${win_ip}" ]; then
    rm -f "${runtime_xml}"
    export FASTDDS_DEFAULT_PROFILES_FILE="${base_xml}"
    return 0
  fi
  rpi_ip="${rpi_ip:-192.168.10.2}"
  win_ip="${win_ip:-192.168.10.10}"
  if [ "${rpi_ip}" = "192.168.10.2" ] && [ "${win_ip}" = "192.168.10.10" ]; then
    rm -f "${runtime_xml}"
    export FASTDDS_DEFAULT_PROFILES_FILE="${base_xml}"
    return 0
  fi
  python3 - "${rpi_ip}" "${win_ip}" "${runtime_xml}" <<'PY'
import ipaddress
import sys

rpi_ip, win_ip, out_path = sys.argv[1], sys.argv[2], sys.argv[3]
for label, addr in (("RPI_IP", rpi_ip), ("WINDOWS_ETH_IP", win_ip)):
    try:
        ipaddress.IPv4Address(addr)
    except ValueError as exc:
        raise SystemExit(f"[gateway][ERROR] Adresse IPv4 invalide pour {label}={addr!r}: {exc}")

wl = ["127.0.0.1"] if rpi_ip == "127.0.0.1" else ["127.0.0.1", rpi_ip]
peers = ["127.0.0.1"] if win_ip == "127.0.0.1" else ["127.0.0.1", win_ip]

wl_xml = "\n".join(f"                <address>{a}</address>" for a in wl)
peers_xml = "\n".join(
    f"                    <locator>\n                        <udpv4>\n                            <address>{a}</address>\n                        </udpv4>\n                    </locator>"
    for a in peers
)

xml = f"""<?xml version="1.0" encoding="UTF-8" ?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
    <transport_descriptors>
        <transport_descriptor>
            <transport_id>rpi_udp_unicast</transport_id>
            <type>UDPv4</type>
            <interfaceWhiteList>
{wl_xml}
            </interfaceWhiteList>
        </transport_descriptor>
    </transport_descriptors>
    <participant profile_name="rpi_gateway_participant" is_default_profile="true">
        <rtps>
            <userTransports>
                <transport_id>rpi_udp_unicast</transport_id>
            </userTransports>
            <useBuiltinTransports>false</useBuiltinTransports>
            <builtin>
                <discovery_config>
                    <discoveryProtocol>SIMPLE</discoveryProtocol>
                    <leaseDuration><sec>6</sec></leaseDuration>
                    <leaseAnnouncement><sec>1</sec></leaseAnnouncement>
                </discovery_config>
                <initialPeersList>
{peers_xml}
                </initialPeersList>
            </builtin>
        </rtps>
    </participant>
</profiles>
"""
with open(out_path, "w", encoding="utf-8") as fh:
    fh.write(xml)
PY
  export FASTRTPS_DEFAULT_PROFILES_FILE="${runtime_xml}"
  export FASTDDS_DEFAULT_PROFILES_FILE="${runtime_xml}"
}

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
    export ROS_MASTER_URI="${ROS_MASTER_URI:-http://192.168.10.50:11311}"
    export ROS_IP="${ROS_IP:-192.168.10.2}"
    configure_fastdds_profile
    echo "[gateway] Démarrage Couche 1 : ros1_bridge (parameter_bridge)"
    echo "[gateway] ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42} | RMW=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
    echo "[gateway] FASTDDS XML=${FASTRTPS_DEFAULT_PROFILES_FILE:-<défaut>} (RPI_IP=${RPI_IP:-192.168.10.2}, WIN_IP=${WINDOWS_ETH_IP:-192.168.10.10})"

    if [ ! -f "${BRIDGE_CONFIG_FILE}" ]; then
      echo "[gateway][ERROR] Fichier liste blanche introuvable : ${BRIDGE_CONFIG_FILE}" >&2
      exit 1
    fi

    # Exécuter l'attente Master + rosparam load en sous-shell ROS 1 pur (zéro shadowing PYTHONPATH par Jazzy)
    (
      source_ros1_only
      wait_for_ros1_master || exit 1
      echo "[gateway] Chargement de la liste blanche YAML sur le Parameter Server ROS 1 : ${BRIDGE_CONFIG_FILE}"
      rosparam load "${BRIDGE_CONFIG_FILE}"
    )

    source_bridge_dual
    exec ros2 run ros1_bridge parameter_bridge
    ;;

  watchdog)
    source_ros2_only
    configure_fastdds_profile
    echo "[gateway] Démarrage Watchdog réseau & fail-safe (FASTDDS XML=${FASTRTPS_DEFAULT_PROFILES_FILE:-<défaut>})"
    exec python3 /opt/gateway/facade_nodes/watchdog/network_watchdog.py
    ;;

  ned_facade)
    export ROS_MASTER_URI="${ROS_MASTER_URI:-http://192.168.10.50:11311}"
    export ROS_IP="${ROS_IP:-192.168.10.2}"
    source_ros2_only
    configure_fastdds_profile
    echo "[gateway] Démarrage Couche 2 (optionnelle) : Façade Niryo Ned (ROS_MASTER_URI=${ROS_MASTER_URI})"
    # Le worker ROS 1 de la façade tourne dans un sous-processus ROS One pur (zéro conflit PYTHONPATH avec Jazzy)
    exec python3 /opt/gateway/facade_nodes/niryo_ned/ned_facade_node.py
    ;;

  ros1)
    shift
    if [ "$#" -eq 0 ]; then
      echo "[gateway][ERROR] Usage: entrypoint.sh ros1 <commande> [args...]" >&2
      exit 2
    fi
    source_ros1_only
    exec "$@"
    ;;

  ros1_wait)
    shift
    if [ "$#" -eq 0 ]; then
      echo "[gateway][ERROR] Usage: entrypoint.sh ros1_wait <commande> [args...]" >&2
      exit 2
    fi
    source_ros1_only
    wait_for_ros1_master || exit 1
    exec "$@"
    ;;

  *)
    source_bridge_dual
    exec "$@"
    ;;
esac
