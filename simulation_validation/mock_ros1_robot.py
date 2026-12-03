#!/usr/bin/env python3
"""Simulateur de robot ROS 1 générique (N axes, 100 % indépendant de Niryo).

Utilisé dans simulation_validation/ pour prouver que la Couche 1 (`ros1_bridge`)
et le client MATLAB R2026b fonctionnent sans modification avec n'importe quel
robot ROS 1 publiant /joint_states, /tf, /tf_static (latched) et consommant
trajectory_msgs/JointTrajectory.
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
        if not self.joint_names:
            raise ValueError("joint_names must not be empty")
        self.positions = [0.0] * len(self.joint_names)
        self.velocities = [0.0] * len(self.joint_names)
        self._target: list[float] | None = None
        self._start_pos: list[float] = list(self.positions)
        self._move_start: float = 0.0
        self._move_duration: float = 0.0

    def set_trajectory_target(
        self, names: list[str], target_positions: list[float], duration_s: float, now: float
    ) -> None:
        if names and len(names) != len(target_positions):
            raise ValueError("names and target_positions lengths must match")
        name_to_idx = {n: i for i, n in enumerate(self.joint_names)}
        next_target = list(self.positions)
        if names:
            for name, val in zip(names, target_positions, strict=True):
                if name in name_to_idx:
                    next_target[name_to_idx[name]] = float(val)
        elif len(target_positions) == len(self.joint_names):
            next_target = [float(v) for v in target_positions]
        else:
            raise ValueError("target_positions length must match joint_names when names is empty")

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

        self.positions = [s + smooth * (t - s) for s, t in zip(self._start_pos, self._target, strict=True)]
        self.velocities = [dsmooth * (t - s) for s, t in zip(self._start_pos, self._target, strict=True)]
        return list(self.positions), list(self.velocities)


def parse_joint_names_env(raw: str | None) -> list[str]:
    if not raw or not raw.strip():
        return [f"joint_{i}" for i in range(1, 7)]
    names = [part.strip() for part in raw.split(",") if part.strip()]
    return names or [f"joint_{i}" for i in range(1, 7)]


def _run_ros1_node() -> int:
    try:
        import rospy
        from geometry_msgs.msg import TransformStamped
        from sensor_msgs.msg import JointState
        from tf2_msgs.msg import TFMessage
        from trajectory_msgs.msg import JointTrajectory
    except ImportError as exc:
        print(f"[sim][ERROR] rospy/msgs introuvables ({exc}). Exécuter dans le conteneur ROS One pur.", file=sys.stderr)
        return 1

    rate_hz = float(os.environ.get("PUBLISH_RATE_HZ", "50"))
    cmd_topic = os.environ.get("CMD_TOPIC", "/joint_trajectory_controller/command")
    joint_names = parse_joint_names_env(os.environ.get("JOINT_NAMES"))

    rospy.init_node("generic_ros1_robot_sim", anonymous=False)
    sim = GenericArmKinematicsSim(joint_names=joint_names)
    t0 = time.monotonic()

    def _on_trajectory(msg: JointTrajectory) -> None:
        if not msg.points:
            return
        last_pt = msg.points[-1]
        dur = last_pt.time_from_start.to_sec() if hasattr(last_pt.time_from_start, "to_sec") else 2.0
        try:
            sim.set_trajectory_target(list(msg.joint_names), list(last_pt.positions), dur, time.monotonic() - t0)
            rospy.loginfo("Nouvelle consigne reçue (%d axes, durée=%.2fs)", len(last_pt.positions), dur)
        except ValueError as exc:
            rospy.logwarn("Consigne trajectoire ignorée : %s", exc)

    pub = rospy.Publisher("/joint_states", JointState, queue_size=10)
    tf_pub = rospy.Publisher("/tf", TFMessage, queue_size=20)
    tf_static_pub = rospy.Publisher("/tf_static", TFMessage, queue_size=1, latch=True)
    rospy.Subscriber(cmd_topic, JointTrajectory, _on_trajectory, queue_size=5)

    # Publier une transformée statique world -> base_link (latched -> TransientLocal côté ROS 2)
    static_tf = TransformStamped()
    static_tf.header.stamp = rospy.Time.now()
    static_tf.header.frame_id = "world"
    static_tf.child_frame_id = "base_link"
    static_tf.transform.rotation.w = 1.0
    tf_static_pub.publish(TFMessage(transforms=[static_tf]))

    rate = rospy.Rate(rate_hz)
    rospy.loginfo(
        "Robot ROS 1 générique démarré (%d axes=%s, %.1f Hz, cmd=%s)",
        len(sim.joint_names),
        ",".join(sim.joint_names),
        rate_hz,
        cmd_topic,
    )

    tick = 0
    while not rospy.is_shutdown():
        pos, vel = sim.step(time.monotonic() - t0)
        stamp = rospy.Time.now()
        js = JointState()
        js.header.stamp = stamp
        js.header.frame_id = "base_link"
        js.name = sim.joint_names
        js.position = pos
        js.velocity = vel
        js.effort = [0.0] * len(sim.joint_names)
        pub.publish(js)

        tick += 1
        if tick % 2 == 0:
            dyn_tf = TransformStamped()
            dyn_tf.header.stamp = stamp
            dyn_tf.header.frame_id = "base_link"
            dyn_tf.child_frame_id = "link_1"
            dyn_tf.transform.translation.z = 0.1065
            half_yaw = 0.5 * pos[0]
            dyn_tf.transform.rotation.z = math.sin(half_yaw)
            dyn_tf.transform.rotation.w = math.cos(half_yaw)
            tf_pub.publish(TFMessage(transforms=[dyn_tf]))

        rate.sleep()

    return 0


if __name__ == "__main__":
    sys.exit(_run_ros1_node())
