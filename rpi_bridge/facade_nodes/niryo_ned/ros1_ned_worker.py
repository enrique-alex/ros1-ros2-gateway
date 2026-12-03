#!/usr/bin/env python3
"""Worker ROS 1 pur (exécuté sous /opt/ros/one/setup.bash sans PYTHONPATH Jazzy).

Isolé du processus ROS 2 (`ned_facade_node.py`) pour éviter tout conflit de
paquets Python (`std_msgs`, `sensor_msgs`) entre ROS One et ROS 2 Jazzy.

Modes CLI :
  - `watch-status` : s'abonne à `/niryo_robot_status/robot_status` et écrit une
                     ligne JSON par message sur stdout.
  - `call-service <calibrate|learning_mode|stop> [arg]` : appelle le service
                     propriétaire Niryo via `rospy.ServiceProxy` avec nos types
                     filaires vérifiés et vérifie `CommandStatus.SUCCESS == 1`.
"""

from __future__ import annotations

import json
import sys
from pathlib import Path

try:
    from niryo_ros1_types import (
        NiryoRobotStatus,
        NiryoSetBool,
        NiryoSetInt,
        NiryoTrigger,
    )
except ImportError:
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    from niryo_ros1_types import (
        NiryoRobotStatus,
        NiryoSetBool,
        NiryoSetInt,
        NiryoTrigger,
    )

COMMAND_STATUS_SUCCESS = 1


def _watch_status() -> int:
    import rospy  # type: ignore[import-not-found]

    rospy.init_node("gateway_ned_status_watcher", anonymous=True, disable_signals=True)

    def _on_status(msg: NiryoRobotStatus) -> None:
        payload = {
            "robot_status": int(msg.robot_status),
            "robot_status_str": str(msg.robot_status_str),
            "robot_message": str(msg.robot_message),
            "logs_status": int(msg.logs_status),
            "out_of_bounds": bool(msg.out_of_bounds),
            "rpi_overheating": bool(msg.rpi_overheating),
        }
        print(json.dumps(payload, ensure_ascii=False, separators=(",", ":")), flush=True)

    rospy.Subscriber("/niryo_robot_status/robot_status", NiryoRobotStatus, _on_status, queue_size=5)
    rospy.spin()
    return 0


def _call_service(action: str, raw_arg: str | None) -> int:
    import rospy  # type: ignore[import-not-found]

    rospy.init_node("gateway_ned_srv_caller", anonymous=True, disable_signals=True)

    try:
        if action == "calibrate":
            mode = int(raw_arg) if raw_arg is not None else 1
            srv_name = "/niryo_robot/joints_interface/calibrate_motors"
            rospy.wait_for_service(srv_name, timeout=5.0)
            proxy = rospy.ServiceProxy(srv_name, NiryoSetInt)
            resp = proxy(mode)
        elif action == "learning_mode":
            enable = str(raw_arg).lower() in ("1", "true", "yes", "on")
            srv_name = "/niryo_robot/learning_mode/activate"
            rospy.wait_for_service(srv_name, timeout=5.0)
            proxy = rospy.ServiceProxy(srv_name, NiryoSetBool)
            resp = proxy(enable)
        elif action == "stop":
            srv_name = "/niryo_robot_arm_commander/stop_command"
            rospy.wait_for_service(srv_name, timeout=3.0)
            proxy = rospy.ServiceProxy(srv_name, NiryoTrigger)
            resp = proxy()
        else:
            out = {"success": False, "status": -50, "message": f"Action inconnue: {action}"}
            print(json.dumps(out, ensure_ascii=False))
            return 2

        ok = int(resp.status) == COMMAND_STATUS_SUCCESS
        msg = str(resp.message or "").strip() or (
            f"status={resp.status}" if not ok else "OK"
        )
        out = {"success": ok, "status": int(resp.status), "message": msg}
        print(json.dumps(out, ensure_ascii=False))
        return 0
    except Exception as exc:  # noqa: BLE001 — frontière CLI JSON du worker ROS 1
        out = {"success": False, "status": -20, "message": f"Erreur appel ROS 1 ({action}): {exc}"}
        print(json.dumps(out, ensure_ascii=False))
        return 1


def main(argv: list[str]) -> int:
    if len(argv) < 2:
        print("Usage: ros1_ned_worker.py <watch-status|call-service> ...", file=sys.stderr)
        return 2
    cmd = argv[1]
    if cmd == "watch-status":
        return _watch_status()
    if cmd == "call-service" and len(argv) >= 3:
        arg = argv[3] if len(argv) >= 4 else None
        return _call_service(argv[2], arg)
    print(f"Commande invalide: {argv[1:]}", file=sys.stderr)
    return 2


if __name__ == "__main__":
    sys.exit(main(sys.argv))
