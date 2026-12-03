#!/usr/bin/env python3
"""Simulateur de robot ROS 1 générique (6 axes, 100 % indépendant de Niryo).

Utilisé dans simulation_validation/ pour prouver que la Couche 1 (`ros1_bridge`)
et le client MATLAB R2026b fonctionnent sans modification avec n'importe quel
robot ROS 1 publiant /joint_states et consommant trajectory_msgs/JointTrajectory.
"""

from __future__ import annotations

import math
import os
import sys
import time


class GenericArmKinematicsSim:
    """Modèle d'interpolation articulaire pur Python (testable sans ROS 1)."""

    def __init__(self, joint_names: list[str] | None = None) -> None:
        self.joint_names = joint_names or [f"joint_{i}" for i in range(1, 7)]
        self.positions = [0.0] * len(self.joint_names)
        self.velocities = [0.0] * len(self.joint_names)
        self._target: list[float] | None = None
        self._start_pos: list[float] = list(self.positions)
        self._move_start: float = 0.0
        self._move_duration: float = 0.0

    def set_trajectory_target(self, names: list[str], target_positions: list[float], duration_s: float, now: float) -> None:
        if len(names) != len(target_positions):
            raise ValueError("names and target_positions lengths must match")
        name_to_idx = {n: i for i, n in enumerate(self.joint_names)}
        next_target = list(self.positions)
        for name, val in zip(names, target_positions):
            if name in name_to_idx:
                next_target[name_to_idx[name]] = float(val)
        self._start_pos = list(self.positions)
        self._target = next_target
        self._move_start = float(now)
        self._move_duration = max(0.05, float(duration_s))

    def step(self, now: float) -> tuple[list[float], list[float]]:
        if self._target is None:
            # Mouvement sinusoïdal doux de démonstration en l'absence de commande
            self.positions = [0.25 * math.sin(0.6 * now + 0.5 * i) for i in range(len(self.joint_names))]
            self.velocities = [0.25 * 0.6 * math.cos(0.6 * now + 0.5 * i) for i in range(len(self.joint_names))]
            return list(self.positions), list(self.velocities)

        elapsed = max(0.0, float(now) - self._move_start)
        alpha = min(1.0, elapsed / self._move_duration)
        # Profil cosinus lisse (vitesse nulle au départ et à l'arrivée)
        smooth = 0.5 * (1.0 - math.cos(math.pi * alpha))
        dsmooth = (0.5 * math.pi / self._move_duration) * math.sin(math.pi * alpha) if alpha < 1.0 else 0.0

        self.positions = [
            s + smooth * (t - s) for s, t in zip(self._start_pos, self._target)
        ]
        self.velocities = [
            dsmooth * (t - s) for s, t in zip(self._start_pos, self._target)
        ]
        return list(self.positions), list(self.velocities)


def _run_ros1_node() -> int:
    try:
        import rospy
        from sensor_msgs.msg import JointState
        from trajectory_msgs.msg import JointTrajectory
    except ImportError as exc:
        print(f"[sim][ERROR] rospy introuvable ({exc}). Exécuter dans le conteneur ROS One.", file=sys.stderr)
        return 1

    rate_hz = float(os.environ.get("PUBLISH_RATE_HZ", "50"))
    cmd_topic = os.environ.get("CMD_TOPIC", "/joint_trajectory_controller/command")

    rospy.init_node("generic_ros1_robot_sim", anonymous=False)
    sim = GenericArmKinematicsSim()
    t0 = time.monotonic()

    def _on_trajectory(msg: JointTrajectory) -> None:
        if not msg.points:
            return
        last_pt = msg.points[-1]
        dur = last_pt.time_from_start.to_sec() if hasattr(last_pt.time_from_start, "to_sec") else 2.0
        sim.set_trajectory_target(list(msg.joint_names), list(last_pt.positions), dur, time.monotonic() - t0)
        rospy.loginfo("Nouvelle consigne reçue (%d axes, durée=%.2fs)", len(last_pt.positions), dur)

    pub = rospy.Publisher("/joint_states", JointState, queue_size=10)
    rospy.Subscriber(cmd_topic, JointTrajectory, _on_trajectory, queue_size=5)
    rate = rospy.Rate(rate_hz)
    rospy.loginfo("Robot ROS 1 générique démarré (%.1f Hz, cmd=%s)", rate_hz, cmd_topic)

    while not rospy.is_shutdown():
        pos, vel = sim.step(time.monotonic() - t0)
        js = JointState()
        js.header.stamp = rospy.Time.now()
        js.name = sim.joint_names
        js.position = pos
        js.velocity = vel
        js.effort = [0.0] * len(sim.joint_names)
        pub.publish(js)
        rate.sleep()

    return 0


if __name__ == "__main__":
    sys.exit(_run_ros1_node())
