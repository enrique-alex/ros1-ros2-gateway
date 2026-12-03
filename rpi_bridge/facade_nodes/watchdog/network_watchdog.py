#!/usr/bin/env python3
"""Watchdog réseau & fail-safe pour la passerelle ROS 1 <-> ROS 2 (REQ-SAFE-02).

Surveille la fraîcheur de `/joint_states` (lien robot) et de `/gateway/matlab_heartbeat`
(lien supervision MATLAB), publie l'état JSON sur `/gateway/watchdog_state` (`std_msgs/String`)
et émet un heartbeat passerelle sur `/gateway/heartbeat` (`std_msgs/Header`).
"""

from __future__ import annotations

import json
import logging
import os
import sys
import time
from dataclasses import asdict, dataclass
from enum import StrEnum

LOG = logging.getLogger("gateway.watchdog")


class WatchdogState(StrEnum):
    INIT = "INIT"
    OK = "OK"
    DEGRADED = "DEGRADED"
    FAILSAFE = "FAILSAFE"


@dataclass(frozen=True)
class WatchdogSnapshot:
    state: str
    reason: str
    joint_age_sec: float | None
    matlab_age_sec: float | None
    timeout_sec: float
    timestamp_unix: float

    def to_json(self) -> str:
        return json.dumps(asdict(self), ensure_ascii=False, separators=(",", ":"))


class WatchdogStateMachine:
    """Machine d'états pure (sans dépendance ROS) pour tests unitaires déterministes."""

    def __init__(self, timeout_sec: float = 1.5, require_matlab_heartbeat: bool = False) -> None:
        if timeout_sec <= 0.0:
            raise ValueError("timeout_sec must be strictly positive")
        self.timeout_sec = float(timeout_sec)
        self.require_matlab_heartbeat = bool(require_matlab_heartbeat)
        self._last_joint_mono: float | None = None
        self._last_matlab_mono: float | None = None
        self._matlab_ever_seen = False

    def record_joint_state(self, mono_now: float) -> None:
        self._last_joint_mono = float(mono_now)

    def record_matlab_heartbeat(self, mono_now: float) -> None:
        self._last_matlab_mono = float(mono_now)
        self._matlab_ever_seen = True

    def evaluate(self, mono_now: float, unix_now: float | None = None) -> WatchdogSnapshot:
        ts_unix = time.time() if unix_now is None else float(unix_now)

        joint_age: float | None = None
        if self._last_joint_mono is not None:
            joint_age = max(0.0, float(mono_now) - self._last_joint_mono)

        matlab_age: float | None = None
        if self._last_matlab_mono is not None:
            matlab_age = max(0.0, float(mono_now) - self._last_matlab_mono)

        if joint_age is None:
            return WatchdogSnapshot(
                state=WatchdogState.INIT.value,
                reason="En attente du premier message /joint_states",
                joint_age_sec=None,
                matlab_age_sec=round(matlab_age, 3) if matlab_age is not None else None,
                timeout_sec=self.timeout_sec,
                timestamp_unix=round(ts_unix, 3),
            )

        if joint_age > self.timeout_sec:
            return WatchdogSnapshot(
                state=WatchdogState.FAILSAFE.value,
                reason=f"Perte flux /joint_states ({joint_age:.2f}s > {self.timeout_sec:.2f}s)",
                joint_age_sec=round(joint_age, 3),
                matlab_age_sec=round(matlab_age, 3) if matlab_age is not None else None,
                timeout_sec=self.timeout_sec,
                timestamp_unix=round(ts_unix, 3),
            )

        matlab_expected = self.require_matlab_heartbeat or self._matlab_ever_seen
        if matlab_expected and (matlab_age is None or matlab_age > self.timeout_sec):
            age_txt = "jamais reçu" if matlab_age is None else f"{matlab_age:.2f}s"
            return WatchdogSnapshot(
                state=WatchdogState.DEGRADED.value,
                reason=f"Perte heartbeat client MATLAB ({age_txt} > {self.timeout_sec:.2f}s)",
                joint_age_sec=round(joint_age, 3),
                matlab_age_sec=round(matlab_age, 3) if matlab_age is not None else None,
                timeout_sec=self.timeout_sec,
                timestamp_unix=round(ts_unix, 3),
            )

        return WatchdogSnapshot(
            state=WatchdogState.OK.value,
            reason="Liens nominaux",
            joint_age_sec=round(joint_age, 3),
            matlab_age_sec=round(matlab_age, 3) if matlab_age is not None else None,
            timeout_sec=self.timeout_sec,
            timestamp_unix=round(ts_unix, 3),
        )


def _run_ros_node() -> int:
    try:
        import rclpy
        import rclpy.executors as rclpy_executors
        from rclpy.node import Node
        from rclpy.qos import (
            DurabilityPolicy,
            HistoryPolicy,
            QoSProfile,
            ReliabilityPolicy,
        )
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Header, String
    except ImportError as exc:
        LOG.error("rclpy introuvable (%s). Exécuter dans le conteneur ROS 2 Jazzy.", exc)
        return 1

    external_shutdown_exc = getattr(rclpy_executors, "ExternalShutdownException", None)
    shutdown_exceptions: tuple[type[BaseException], ...] = (
        (KeyboardInterrupt, external_shutdown_exc)
        if isinstance(external_shutdown_exc, type) and issubclass(external_shutdown_exc, BaseException)
        else (KeyboardInterrupt,)
    )

    timeout_sec = float(os.environ.get("WATCHDOG_TIMEOUT_SEC", "1.5"))
    joint_topic = os.environ.get("JOINT_STATES_TOPIC", "/joint_states")
    sm = WatchdogStateMachine(timeout_sec=timeout_sec)

    rclpy.init()

    class NetworkWatchdogNode(Node):
        def __init__(self) -> None:
            super().__init__("gateway_watchdog")
            self._last_logged_state: str | None = None

            joint_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=10,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
            )
            hb_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=5,
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
            )
            state_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )

            self.create_subscription(JointState, joint_topic, self._on_joint_state, joint_qos)
            self.create_subscription(Header, "/gateway/matlab_heartbeat", self._on_matlab_hb, hb_qos)
            self._hb_pub = self.create_publisher(Header, "/gateway/heartbeat", hb_qos)
            self._state_pub = self.create_publisher(String, "/gateway/watchdog_state", state_qos)
            self.create_timer(0.25, self._tick)  # 4 Hz -> détection largement < 1,5 s

            self.get_logger().info(
                f"Watchdog démarré : topic={joint_topic}, timeout={timeout_sec:.2f}s"
            )

        def _on_joint_state(self, _msg: JointState) -> None:
            sm.record_joint_state(time.monotonic())

        def _on_matlab_hb(self, _msg: Header) -> None:
            sm.record_matlab_heartbeat(time.monotonic())

        def _tick(self) -> None:
            now_mono = time.monotonic()
            snap = sm.evaluate(now_mono)

            hb = Header()
            hb.stamp = self.get_clock().now().to_msg()
            hb.frame_id = snap.state
            self._hb_pub.publish(hb)

            state_msg = String()
            state_msg.data = snap.to_json()
            self._state_pub.publish(state_msg)

            if snap.state != self._last_logged_state:
                self._last_logged_state = snap.state
                if snap.state == WatchdogState.FAILSAFE.value:
                    self.get_logger().error(f"[WATCHDOG] {snap.state} — {snap.reason}")
                elif snap.state == WatchdogState.DEGRADED.value:
                    self.get_logger().warning(f"[WATCHDOG] {snap.state} — {snap.reason}")
                else:
                    self.get_logger().info(f"[WATCHDOG] {snap.state} — {snap.reason}")

    node = NetworkWatchdogNode()
    try:
        rclpy.spin(node)
    except shutdown_exceptions:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, format="[%(asctime)s][%(name)s] %(levelname)s: %(message)s")
    sys.exit(_run_ros_node())
