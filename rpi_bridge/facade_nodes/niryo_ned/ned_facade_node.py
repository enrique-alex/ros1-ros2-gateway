#!/usr/bin/env python3
"""Couche 2 (optionnelle) : Façade Niryo Ned -> Interfaces ROS 2 standards.

Traduit les services/messages propriétaires Niryo Ned (ROS 1) en interfaces
ROS 2 100 % standards (`std_srvs/Trigger`, `std_srvs/SetBool`, `std_msgs/String` JSON)
afin que MATLAB R2026b sous Windows n'ait jamais besoin de `ros2genmsg`.

Architecture anti-conflit Python :
  - Ce processus tourne en ROS 2 Jazzy (`rclpy`, `std_msgs`, `std_srvs`).
  - Les appels ROS 1 (`rospy` + `niryo_ros1_types.py`) et l'abonnement live à
    `/niryo_robot_status/robot_status` sont isolés dans `ros1_ned_worker.py`
    lancé sous `/opt/ros/one/setup.bash` pur (zéro collision `std_msgs` ROS 1/2).
  - La logique métier (conversion JSON, codes statut, détection de fraîcheur)
    est découplée des imports ROS pour rester testable unitairement hors Pi.
"""

from __future__ import annotations

import json
import logging
import os
import subprocess
import sys
import threading
import time
from collections.abc import Callable
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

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
NIRYO_COMMAND_SUCCESS = 1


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
    source_fresh: bool = True

    def to_json(self) -> str:
        return json.dumps(asdict(self), ensure_ascii=False, separators=(",", ":"))


def normalize_robot_status(
    robot_status: int,
    robot_message: str = "",
    out_of_bounds: bool = False,
    rpi_overheating: bool = False,
    now: float | None = None,
    source_fresh: bool = True,
) -> NormalizedNedStatus:
    """Convertit un état Niryo RobotStatus brut en structure normalisée JSON."""
    ts = time.time() if now is None else float(now)
    code = int(robot_status)
    label = NIRYO_STATUS_LABELS.get(code, f"UNMAPPED_{code}")
    # Sain uniquement si source fraîche, pas d'erreur (< 5), pas d'ESTOP (13), pas hors limites/surchauffe
    is_healthy = (
        bool(source_fresh)
        and (code >= 5)
        and (code != 13)
        and (not out_of_bounds)
        and (not rpi_overheating)
    )
    return NormalizedNedStatus(
        timestamp_unix=round(ts, 3),
        robot_status=code,
        robot_status_label=label,
        robot_message=str(robot_message or "").strip(),
        out_of_bounds=bool(out_of_bounds),
        rpi_overheating=bool(rpi_overheating),
        is_healthy=is_healthy,
        source_fresh=bool(source_fresh),
    )


def parse_worker_service_json(stdout_text: str, stderr_text: str, returncode: int) -> tuple[bool, str]:
    """Analyse la réponse JSON du worker ROS 1 en vérifiant CommandStatus == 1."""
    raw = (stdout_text or "").strip()
    if raw:
        last_line = raw.splitlines()[-1]
        try:
            data = json.loads(last_line)
            if isinstance(data, dict) and "success" in data:
                status_code = data.get("status")
                ok = bool(data["success"]) and (status_code is None or int(status_code) == NIRYO_COMMAND_SUCCESS)
                msg = str(data.get("message") or "").strip()
                if not ok and status_code is not None and f"status={status_code}" not in msg:
                    msg = f"{msg} (CommandStatus={status_code})" if msg else f"CommandStatus={status_code}"
                return format_service_result(ok, msg)
        except (ValueError, TypeError):
            pass
    err = (stderr_text or stdout_text).strip() or f"Worker exit code {returncode}"
    return format_service_result(False, err)


class NedStatusTracker:
    """Suit le dernier RobotStatus réel reçu (ne fabrique jamais un faux STANDBY)."""

    def __init__(self, stale_timeout_sec: float = 5.0) -> None:
        if stale_timeout_sec <= 0.0:
            raise ValueError("stale_timeout_sec must be strictly positive")
        self.stale_timeout_sec = float(stale_timeout_sec)
        self._last_mono: float | None = None
        self._last_raw: dict[str, Any] | None = None

    def update(self, raw_payload: dict[str, Any], mono_now: float) -> None:
        self._last_raw = dict(raw_payload)
        self._last_mono = float(mono_now)

    def current_status(self, mono_now: float, unix_now: float | None = None) -> NormalizedNedStatus:
        if self._last_raw is None or self._last_mono is None:
            return normalize_robot_status(
                robot_status=0,
                robot_message="En attente de /niryo_robot_status/robot_status (ROS 1)",
                now=unix_now,
                source_fresh=False,
            )
        age = max(0.0, float(mono_now) - self._last_mono)
        if age > self.stale_timeout_sec:
            return normalize_robot_status(
                robot_status=0,
                robot_message=(
                    f"Flux /niryo_robot_status/robot_status expiré ({age:.1f}s > {self.stale_timeout_sec:.1f}s)"
                ),
                out_of_bounds=bool(self._last_raw.get("out_of_bounds", False)),
                rpi_overheating=bool(self._last_raw.get("rpi_overheating", False)),
                now=unix_now,
                source_fresh=False,
            )
        return normalize_robot_status(
            robot_status=int(self._last_raw.get("robot_status", 0)),
            robot_message=str(self._last_raw.get("robot_message", "")),
            out_of_bounds=bool(self._last_raw.get("out_of_bounds", False)),
            rpi_overheating=bool(self._last_raw.get("rpi_overheating", False)),
            now=unix_now,
            source_fresh=True,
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
        self._calibrate_lock = threading.Lock()

    def handle_calibrate_auto(self) -> tuple[bool, str]:
        # Sérialisation non-bloquante : évite deux calibrations simultanées sur le bras
        # et empêche la saturation des 4 threads du MultiThreadedExecutor (garde /stop libre).
        if not self._calibrate_lock.acquire(blocking=False):
            return format_service_result(False, "Calibration déjà en cours")
        try:
            ok, msg = self._calibrate_fn(NIRYO_CALIBRATE_AUTO)
            return format_service_result(ok, msg)
        except Exception as exc:  # noqa: BLE001 — garde-fou frontière service ROS 2
            return format_service_result(False, f"Calibrate error: {exc}")
        finally:
            self._calibrate_lock.release()

    def handle_learning_mode(self, enable: bool) -> tuple[bool, str]:
        try:
            ok, msg = self._learning_mode_fn(bool(enable))
            return format_service_result(ok, msg)
        except Exception as exc:  # noqa: BLE001 — garde-fou frontière service ROS 2
            return format_service_result(False, f"Learning mode error: {exc}")

    def handle_stop(self) -> tuple[bool, str]:
        try:
            ok, msg = self._stop_fn()
            return format_service_result(ok, msg)
        except Exception as exc:  # noqa: BLE001 — garde-fou frontière service ROS 2
            return format_service_result(False, f"Stop command error: {exc}")


def _ros1_worker_cmd(args: list[str]) -> list[str]:
    """Construit la commande lançant ros1_ned_worker.py dans un environnement ROS 1 pur."""
    worker_path = str(Path(__file__).resolve().parent / "ros1_ned_worker.py")
    entrypoint = "/opt/gateway/entrypoint.sh"
    if os.path.isfile(entrypoint):
        return [entrypoint, "ros1", "python3", worker_path, *args]
    return ["bash", "-c", 'source /opt/ros/one/setup.bash && exec python3 "$@"', "_", worker_path, *args]


def _run_ros_node() -> int:
    """Point d'entrée ROS 2 + worker ROS 1 isolé exécuté dans le conteneur RPi 4."""
    try:
        import rclpy
        import rclpy.executors as rclpy_executors
        from rclpy.callback_groups import ReentrantCallbackGroup
        from rclpy.executors import MultiThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import (
            DurabilityPolicy,
            HistoryPolicy,
            QoSProfile,
            ReliabilityPolicy,
        )
        from std_msgs.msg import String
        from std_srvs.srv import SetBool, Trigger
    except ImportError as exc:
        LOG.error("rclpy introuvable (%s). Exécuter dans le conteneur ROS 2 Jazzy.", exc)
        return 1

    external_shutdown_exc = getattr(rclpy_executors, "ExternalShutdownException", None)
    shutdown_exceptions: tuple[type[BaseException], ...] = (
        (KeyboardInterrupt, external_shutdown_exc)
        if isinstance(external_shutdown_exc, type) and issubclass(external_shutdown_exc, BaseException)
        else (KeyboardInterrupt,)
    )

    stale_timeout = float(os.environ.get("NED_STATUS_TIMEOUT_SEC", "5.0"))
    tracker = NedStatusTracker(stale_timeout_sec=stale_timeout)
    tracker_lock = threading.Lock()
    stop_event = threading.Event()
    watcher_proc_lock = threading.Lock()
    active_watcher_proc: subprocess.Popen[str] | None = None

    def _call_worker(action: str, arg: str | None = None, timeout_s: float = 15.0) -> tuple[bool, str]:
        cli_args = ["call-service", action] + ([arg] if arg is not None else [])
        cmd = _ros1_worker_cmd(cli_args)
        try:
            proc = subprocess.run(
                cmd,
                capture_output=True,
                text=True,
                timeout=timeout_s,
                check=False,
            )
        except subprocess.TimeoutExpired:
            return False, f"Timeout ({timeout_s}s) sur action Niryo '{action}'"
        except OSError as exc:
            return False, f"Impossible de lancer le worker ROS 1 ({exc})"
        return parse_worker_service_json(proc.stdout, proc.stderr, proc.returncode)

    def _status_watcher_loop() -> None:
        nonlocal active_watcher_proc
        while not stop_event.is_set():
            proc: subprocess.Popen[str] | None = None
            try:
                # stderr hérité (None) : évite tout deadlock si le tampon stderr se remplit
                proc = subprocess.Popen(
                    _ros1_worker_cmd(["watch-status"]),
                    stdout=subprocess.PIPE,
                    stderr=None,
                    text=True,
                    bufsize=1,
                )
                with watcher_proc_lock:
                    if stop_event.is_set():
                        break
                    active_watcher_proc = proc
                assert proc.stdout is not None
                for line in proc.stdout:
                    if stop_event.is_set():
                        break
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        payload = json.loads(line)
                    except ValueError:
                        continue
                    if isinstance(payload, dict) and "robot_status" in payload:
                        with tracker_lock:
                            tracker.update(payload, time.monotonic())
            except Exception as exc:  # noqa: BLE001 — boucle superviseur résiliente
                LOG.warning("Watcher ROS 1 /niryo_robot_status/robot_status interrompu : %s", exc)
            finally:
                with watcher_proc_lock:
                    if active_watcher_proc is proc:
                        active_watcher_proc = None
                if proc is not None:
                    if proc.poll() is None:
                        proc.terminate()
                        try:
                            proc.wait(timeout=2.0)
                        except subprocess.TimeoutExpired:
                            proc.kill()
                            proc.wait(timeout=2.0)
                    if proc.stdout is not None:
                        proc.stdout.close()
            if not stop_event.is_set():
                stop_event.wait(2.0)

    core = NedFacadeBridgeCore(
        calibrate_fn=lambda mode: _call_worker("calibrate", str(mode), timeout_s=45.0),
        learning_mode_fn=lambda state: _call_worker("learning_mode", "true" if state else "false", timeout_s=10.0),
        stop_fn=lambda: _call_worker("stop", None, timeout_s=5.0),
    )

    rclpy.init()

    class NedFacadeNode(Node):
        def __init__(self) -> None:
            super().__init__("gateway_ned_facade")
            # ReentrantCallbackGroup + MultiThreadedExecutor : /gateway/ned/stop et /status_json
            # restent réactifs même pendant un /gateway/ned/calibrate long (jusqu'à 45 s).
            self._cb_group = ReentrantCallbackGroup()
            status_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self._status_pub = self.create_publisher(String, "/gateway/ned/status_json", status_qos)
            self.create_service(Trigger, "/gateway/ned/calibrate", self._srv_calibrate, callback_group=self._cb_group)
            self.create_service(
                SetBool, "/gateway/ned/learning_mode", self._srv_learning_mode, callback_group=self._cb_group
            )
            self.create_service(Trigger, "/gateway/ned/stop", self._srv_stop, callback_group=self._cb_group)
            self.create_timer(1.0, self._publish_status, callback_group=self._cb_group)
            self.get_logger().info(
                f"Façade Couche 2 Niryo Ned active (ROS_MASTER_URI={os.environ.get('ROS_MASTER_URI', '<unset>')}, "
                f"status_timeout={stale_timeout:.1f}s)"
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

        def _publish_status(self) -> None:
            with tracker_lock:
                status = tracker.current_status(time.monotonic())
            msg = String()
            msg.data = status.to_json()
            self._status_pub.publish(msg)

    node: NedFacadeNode | None = None
    executor: MultiThreadedExecutor | None = None
    watcher_thread = threading.Thread(target=_status_watcher_loop, name="ned-ros1-status-watcher", daemon=True)
    try:
        node = NedFacadeNode()
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(node)
        watcher_thread.start()
        executor.spin()
    except shutdown_exceptions:
        pass
    finally:
        stop_event.set()
        with watcher_proc_lock:
            if active_watcher_proc is not None and active_watcher_proc.poll() is None:
                active_watcher_proc.terminate()
        if watcher_thread.is_alive():
            watcher_thread.join(timeout=2.5)
        if executor is not None:
            executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, format="[%(asctime)s][%(name)s] %(levelname)s: %(message)s")
    sys.exit(_run_ros_node())
