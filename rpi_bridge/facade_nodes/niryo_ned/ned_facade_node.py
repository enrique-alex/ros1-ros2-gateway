#!/usr/bin/env python3
"""Couche 2 (optionnelle) : Façade Niryo Ned -> Interfaces ROS 2 standards.

Traduit les services/messages propriétaires Niryo Ned (ROS 1) en interfaces
ROS 2 100 % standards (`std_srvs/Trigger`, `std_srvs/SetBool`, `std_msgs/String` JSON)
afin que MATLAB R2026b sous Windows n'ait jamais besoin de `ros2genmsg`.

Note : La logique métier (conversion JSON, codes statut Niryo, validation) est
découplée des imports ROS afin d'être testable unitairement hors Raspberry Pi.
"""

from __future__ import annotations

import json
import logging
import os
import sys
import time
from dataclasses import asdict, dataclass
from typing import Any, Callable

LOG = logging.getLogger("gateway.ned_facade")

# Codes vérifiés dans ned_ros/niryo_robot_status/msg/RobotStatus.msg
NIRYO_STATUS_LABELS: dict[int, str] = {
    -7: "UPDATE",
    -6: "REBOOT",
    -5: "SHUTDOWN",
    -4: "FATAL_ERROR",
    -3: "MOTOR_ERROR",
    -2: "COLLISION",
    -1: "USER_PROGRAM_ERROR",
    0: "UNKNOWN",
    1: "BOOTING",
    2: "REBOOT_MOTOR",
    3: "CALIBRATION_NEEDED",
    4: "CALIBRATION_IN_PROGRESS",
    5: "LEARNING_MODE",
    6: "STANDBY",
    7: "MOVING",
    8: "RUNNING_AUTONOMOUS",
    9: "RUNNING_DEBUG",
    10: "PAUSE",
    11: "LEARNING_MODE_AUTONOMOUS",
    12: "LEARNING_TRAJECTORY",
    13: "ESTOP",
}

NIRYO_CALIBRATE_AUTO = 1
NIRYO_CALIBRATE_MANUAL = 2


@dataclass(frozen=True)
class NormalizedNedStatus:
    """Représentation standardisée (indépendante de niryo_robot_status)."""

    timestamp_unix: float
    robot_status: int
    robot_status_label: str
    robot_message: str
    out_of_bounds: bool
    rpi_overheating: bool
    is_healthy: bool

    def to_json(self) -> str:
        return json.dumps(asdict(self), ensure_ascii=False, separators=(",", ":"))


def normalize_robot_status(
    robot_status: int,
    robot_message: str = "",
    out_of_bounds: bool = False,
    rpi_overheating: bool = False,
    now: float | None = None,
) -> NormalizedNedStatus:
    """Convertit un état Niryo RobotStatus brut en structure normalisée JSON."""
    ts = time.time() if now is None else float(now)
    code = int(robot_status)
    label = NIRYO_STATUS_LABELS.get(code, f"UNMAPPED_{code}")
    # Sain si aucun code d'erreur négatif, pas d'ESTOP (13), pas hors limites ni surchauffe
    is_healthy = (code >= 5) and (code != 13) and (not out_of_bounds) and (not rpi_overheating)
    return NormalizedNedStatus(
        timestamp_unix=round(ts, 3),
        robot_status=code,
        robot_status_label=label,
        robot_message=str(robot_message or "").strip(),
        out_of_bounds=bool(out_of_bounds),
        rpi_overheating=bool(rpi_overheating),
        is_healthy=is_healthy,
    )


def format_service_result(success: bool, message: str) -> tuple[bool, str]:
    """Garantit une réponse propre pour std_srvs/Trigger et std_srvs/SetBool."""
    clean_msg = str(message or "").strip() or ("OK" if success else "Service call failed")
    return bool(success), clean_msg


class NedFacadeBridgeCore:
    """Noyau testable de la façade Niryo Ned (injecte les clients ROS 1)."""

    def __init__(
        self,
        calibrate_fn: Callable[[int], tuple[bool, str]],
        learning_mode_fn: Callable[[bool], tuple[bool, str]],
        stop_fn: Callable[[], tuple[bool, str]],
    ) -> None:
        self._calibrate_fn = calibrate_fn
        self._learning_mode_fn = learning_mode_fn
        self._stop_fn = stop_fn

    def handle_calibrate_auto(self) -> tuple[bool, str]:
        try:
            ok, msg = self._calibrate_fn(NIRYO_CALIBRATE_AUTO)
            return format_service_result(ok, msg)
        except Exception as exc:  # pragma: no cover - defensive runtime guard
            return format_service_result(False, f"Calibrate error: {exc}")

    def handle_learning_mode(self, enable: bool) -> tuple[bool, str]:
        try:
            ok, msg = self._learning_mode_fn(bool(enable))
            return format_service_result(ok, msg)
        except Exception as exc:
            return format_service_result(False, f"Learning mode error: {exc}")

    def handle_stop(self) -> tuple[bool, str]:
        try:
            ok, msg = self._stop_fn()
            return format_service_result(ok, msg)
        except Exception as exc:
            return format_service_result(False, f"Stop command error: {exc}")


def _run_ros_node() -> int:
    """Point d'entrée ROS 2 + ROS 1 exécuté dans le conteneur RPi 4."""
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import String
        from std_srvs.srv import SetBool, Trigger
    except ImportError as exc:
        LOG.error("rclpy introuvable (%s). Exécuter dans le conteneur ROS 2 Jazzy.", exc)
        return 1

    # Les types ROS 1 Niryo ne sont pas embarqués dans l'image générique de Couche 1 :
    # on utilise un client générique via subprocess rosservice / rostopic (zéro couplage
    # de compilation avec niryo_robot_msgs dans le Dockerfile générique !).
    import subprocess

    def _call_ros1_service(service_name: str, yaml_args: str, timeout_s: float = 15.0) -> tuple[bool, str]:
        cmd = ["rosservice", "call", service_name, yaml_args]
        try:
            proc = subprocess.run(
                cmd,
                capture_output=True,
                text=True,
                timeout=timeout_s,
                check=False,
            )
        except subprocess.TimeoutExpired:
            return False, f"Timeout ({timeout_s}s) sur {service_name}"
        if proc.returncode != 0:
            err = (proc.stderr or proc.stdout).strip()
            return False, f"Échec ROS 1 {service_name}: {err}"
        return True, (proc.stdout.strip() or f"{service_name} exécuté")

    core = NedFacadeBridgeCore(
        calibrate_fn=lambda mode: _call_ros1_service(
            "/niryo_robot/joints_interface/calibrate_motors", f"{{value: {mode}}}", timeout_s=45.0
        ),
        learning_mode_fn=lambda state: _call_ros1_service(
            "/niryo_robot/learning_mode/activate", f"{{value: {'true' if state else 'false'}}}", timeout_s=10.0
        ),
        stop_fn=lambda: _call_ros1_service(
            "/niryo_robot_arm_commander/stop_command", "{}", timeout_s=5.0
        ),
    )

    rclpy.init()

    class NedFacadeNode(Node):
        def __init__(self) -> None:
            super().__init__("gateway_ned_facade")
            status_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self._status_pub = self.create_publisher(String, "/gateway/ned/status_json", status_qos)
            self.create_service(Trigger, "/gateway/ned/calibrate", self._srv_calibrate)
            self.create_service(SetBool, "/gateway/ned/learning_mode", self._srv_learning_mode)
            self.create_service(Trigger, "/gateway/ned/stop", self._srv_stop)
            self.create_timer(2.0, self._publish_heartbeat_status)
            self.get_logger().info(
                "Façade Couche 2 Niryo Ned active (ROS_MASTER_URI=%s)"
                % os.environ.get("ROS_MASTER_URI", "<unset>")
            )

        def _srv_calibrate(self, _req: Any, resp: Any) -> Any:
            resp.success, resp.message = core.handle_calibrate_auto()
            return resp

        def _srv_learning_mode(self, req: Any, resp: Any) -> Any:
            resp.success, resp.message = core.handle_learning_mode(req.data)
            return resp

        def _srv_stop(self, _req: Any, resp: Any) -> Any:
            resp.success, resp.message = core.handle_stop()
            return resp

        def _publish_heartbeat_status(self) -> None:
            status = normalize_robot_status(
                robot_status=6,
                robot_message="Facade active (mode bridge standard)",
            )
            msg = String()
            msg.data = status.to_json()
            self._status_pub.publish(msg)

    node = NedFacadeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, format="[%(asctime)s][%(name)s] %(levelname)s: %(message)s")
    sys.exit(_run_ros_node())
