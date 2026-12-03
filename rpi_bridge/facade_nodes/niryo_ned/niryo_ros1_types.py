"""Définitions filaires ROS 1 (TCPROS / genpy) légères pour Niryo Ned.

Permet à la Couche 2 (`ros1_ned_worker.py`) d'appeler les services propriétaires
`niryo_robot_msgs/{SetInt,SetBool,Trigger}` et de s'abonner au topic
`/niryo_robot_status/robot_status` (`niryo_robot_status/RobotStatus`) via `rospy`
SANS compiler les paquets Catkin Niryo dans le Dockerfile générique et SANS
aucune dépendance côté MATLAB Windows (`ros2genmsg`).

Les sommes MD5 et schémas binaires ont été vérifiés directement sur
`NiryoRobotics/ned_ros` (`niryo_robot_msgs/srv/*.srv` et
`niryo_robot_status/msg/RobotStatus.msg`).
"""

from __future__ import annotations

import struct
from typing import Any, BinaryIO, ClassVar, Self

try:
    import genpy  # type: ignore[import-not-found]

    _MessageBase = genpy.Message
except ImportError:  # Hors conteneur ROS 1 (tests unitaires Windows/CI)

    class _MessageBase:  # type: ignore[no-redef]
        __slots__: list[str] = []

        def __init__(self, *args: Any, **kwargs: Any) -> None:
            if args and kwargs:
                raise TypeError("cannot specify both positional and keyword args")
            if args:
                if len(args) != len(self.__slots__):
                    raise TypeError(f"expected {len(self.__slots__)} args, got {len(args)}")
                for slot, val in zip(self.__slots__, args, strict=True):
                    setattr(self, slot, val)
            else:
                for k, v in kwargs.items():
                    if k not in self.__slots__:
                        raise AttributeError(f"unknown field {k!r}")
                    setattr(self, k, v)


def _pack_string(buff: BinaryIO, value: str) -> None:
    raw = str(value).encode("utf-8")
    buff.write(struct.pack("<I", len(raw)))
    buff.write(raw)


def _unpack_string(buf: memoryview, offset: int) -> tuple[str, int]:
    end = offset + 4
    if end > len(buf):
        raise ValueError("Truncated ROS 1 string length prefix")
    (length,) = struct.unpack_from("<I", buf, offset)
    offset = end
    end = offset + length
    if end > len(buf):
        raise ValueError("Truncated ROS 1 string payload")
    text = bytes(buf[offset:end]).decode("utf-8", errors="replace")
    return text, end


class NiryoStatusResponse(_MessageBase):
    """Réponse commune aux services niryo_robot_msgs/{SetInt,SetBool,Trigger}."""

    _md5sum = "2c1d00fb8b4e78420f43d93d5292a429"
    _type = "niryo_robot_msgs/TriggerResponse"
    _has_header = False
    _full_text = "int32 status\nstring message\n"
    # Ordre filaire genpy.Message obligatoire (correspond 1:1 à _slot_types)
    __slots__ = ["status", "message"]  # noqa: RUF023
    _slot_types: ClassVar[list[str]] = ["int32", "string"]

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        self.status: int = 0
        self.message: str = ""
        if args or kwargs:
            super().__init__(*args, **kwargs)

    def serialize(self, buff: BinaryIO) -> None:
        buff.write(struct.pack("<i", int(self.status)))
        _pack_string(buff, self.message)

    def deserialize(self, data: bytes) -> NiryoStatusResponse:
        mv = memoryview(data)
        if len(mv) < 4:
            raise ValueError("Truncated NiryoStatusResponse status field")
        (self.status,) = struct.unpack_from("<i", mv, 0)
        self.message, _ = _unpack_string(mv, 4)
        return self

    def serialize_numpy(self, buff: BinaryIO, _numpy: Any) -> None:
        self.serialize(buff)

    def deserialize_numpy(self, data: bytes, _numpy: Any) -> Self:
        return self.deserialize(data)


class NiryoSetIntRequest(_MessageBase):
    _md5sum = "b3087778e93fcd34cc8d65bc54e850d1"
    _type = "niryo_robot_msgs/SetIntRequest"
    _has_header = False
    _full_text = "int32 value\n"
    __slots__ = ["value"]
    _slot_types: ClassVar[list[str]] = ["int32"]

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        self.value: int = 0
        if args or kwargs:
            super().__init__(*args, **kwargs)

    def serialize(self, buff: BinaryIO) -> None:
        buff.write(struct.pack("<i", int(self.value)))

    def deserialize(self, data: bytes) -> NiryoSetIntRequest:
        if len(data) < 4:
            raise ValueError("Truncated NiryoSetIntRequest")
        (self.value,) = struct.unpack_from("<i", data, 0)
        return self

    def serialize_numpy(self, buff: BinaryIO, _numpy: Any) -> None:
        self.serialize(buff)

    def deserialize_numpy(self, data: bytes, _numpy: Any) -> Self:
        return self.deserialize(data)


class NiryoSetIntResponse(NiryoStatusResponse):
    _type = "niryo_robot_msgs/SetIntResponse"


class NiryoSetInt:
    _type = "niryo_robot_msgs/SetInt"
    _md5sum = "f68558c744d504db5de688a7cf32394e"
    _request_class = NiryoSetIntRequest
    _response_class = NiryoSetIntResponse


class NiryoSetBoolRequest(_MessageBase):
    _md5sum = "e431d687bf4b2c65fbd94b12ae0cb5d9"
    _type = "niryo_robot_msgs/SetBoolRequest"
    _has_header = False
    _full_text = "bool value\n"
    __slots__ = ["value"]
    _slot_types: ClassVar[list[str]] = ["bool"]

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        self.value: bool = False
        if args or kwargs:
            super().__init__(*args, **kwargs)

    def serialize(self, buff: BinaryIO) -> None:
        buff.write(struct.pack("<B", 1 if self.value else 0))

    def deserialize(self, data: bytes) -> NiryoSetBoolRequest:
        if len(data) < 1:
            raise ValueError("Truncated NiryoSetBoolRequest")
        self.value = bool(struct.unpack_from("<B", data, 0)[0])
        return self

    def serialize_numpy(self, buff: BinaryIO, _numpy: Any) -> None:
        self.serialize(buff)

    def deserialize_numpy(self, data: bytes, _numpy: Any) -> Self:
        return self.deserialize(data)


class NiryoSetBoolResponse(NiryoStatusResponse):
    _type = "niryo_robot_msgs/SetBoolResponse"


class NiryoSetBool:
    _type = "niryo_robot_msgs/SetBool"
    _md5sum = "26e3a36c26c26a03b8fdc8f132744ba9"
    _request_class = NiryoSetBoolRequest
    _response_class = NiryoSetBoolResponse


class NiryoTriggerRequest(_MessageBase):
    _md5sum = "d41d8cd98f00b204e9800998ecf8427e"
    _type = "niryo_robot_msgs/TriggerRequest"
    _has_header = False
    _full_text = ""
    __slots__: list[str] = []
    _slot_types: ClassVar[list[str]] = []

    def serialize(self, _buff: BinaryIO) -> None:
        return None

    def deserialize(self, _data: bytes) -> NiryoTriggerRequest:
        return self

    def serialize_numpy(self, buff: BinaryIO, _numpy: Any) -> None:
        self.serialize(buff)

    def deserialize_numpy(self, data: bytes, _numpy: Any) -> Self:
        return self.deserialize(data)


class NiryoTriggerResponse(NiryoStatusResponse):
    _type = "niryo_robot_msgs/TriggerResponse"


class NiryoTrigger:
    _type = "niryo_robot_msgs/Trigger"
    _md5sum = "2c1d00fb8b4e78420f43d93d5292a429"
    _request_class = NiryoTriggerRequest
    _response_class = NiryoTriggerResponse


class NiryoRobotStatus(_MessageBase):
    """Message filaire exact niryo_robot_status/RobotStatus."""

    _md5sum = "0f828dba0ec0e4b3d20008ed7ab731e2"
    _type = "niryo_robot_status/RobotStatus"
    _has_header = False
    _full_text = (
        "int8 UPDATE=-7\nint8 REBOOT=-6\nint8 SHUTDOWN=-5\nint8 FATAL_ERROR=-4\n"
        "int8 MOTOR_ERROR=-3\nint8 COLLISION=-2\nint8 USER_PROGRAM_ERROR=-1\n"
        "int8 UNKNOWN=0\nint8 BOOTING=1\nint8 REBOOT_MOTOR=2\nint8 CALIBRATION_NEEDED=3\n"
        "int8 CALIBRATION_IN_PROGRESS=4\nint8 LEARNING_MODE=5\nint8 STANDBY=6\n"
        "int8 MOVING=7\nint8 RUNNING_AUTONOMOUS=8\nint8 RUNNING_DEBUG=9\nint8 PAUSE=10\n"
        "int8 LEARNING_MODE_AUTONOMOUS=11\nint8 LEARNING_TRAJECTORY=12\nint8 ESTOP=13\n"
        "int8 robot_status\nstring robot_status_str\nstring robot_message\n"
        "int8 FATAL=-3\nint8 ERROR=-2\nint8 WARN=-1\nint8 NONE=0\n"
        "int8 logs_status\nstring logs_status_str\nstring logs_message\n"
        "bool out_of_bounds\nbool rpi_overheating\n"
    )
    # Ordre filaire genpy.Message obligatoire (correspond 1:1 à _slot_types)
    __slots__ = [  # noqa: RUF023
        "robot_status",
        "robot_status_str",
        "robot_message",
        "logs_status",
        "logs_status_str",
        "logs_message",
        "out_of_bounds",
        "rpi_overheating",
    ]
    _slot_types: ClassVar[list[str]] = [
        "int8",
        "string",
        "string",
        "int8",
        "string",
        "string",
        "bool",
        "bool",
    ]

    def __init__(self, *args: Any, **kwargs: Any) -> None:
        self.robot_status: int = 0
        self.robot_status_str: str = ""
        self.robot_message: str = ""
        self.logs_status: int = 0
        self.logs_status_str: str = ""
        self.logs_message: str = ""
        self.out_of_bounds: bool = False
        self.rpi_overheating: bool = False
        if args or kwargs:
            super().__init__(*args, **kwargs)

    def serialize(self, buff: BinaryIO) -> None:
        buff.write(struct.pack("<b", int(self.robot_status)))
        _pack_string(buff, self.robot_status_str)
        _pack_string(buff, self.robot_message)
        buff.write(struct.pack("<b", int(self.logs_status)))
        _pack_string(buff, self.logs_status_str)
        _pack_string(buff, self.logs_message)
        buff.write(struct.pack("<BB", 1 if self.out_of_bounds else 0, 1 if self.rpi_overheating else 0))

    def deserialize(self, data: bytes) -> NiryoRobotStatus:
        mv = memoryview(data)
        if len(mv) < 1:
            raise ValueError("Truncated NiryoRobotStatus")
        (self.robot_status,) = struct.unpack_from("<b", mv, 0)
        offset = 1
        self.robot_status_str, offset = _unpack_string(mv, offset)
        self.robot_message, offset = _unpack_string(mv, offset)
        if offset + 1 > len(mv):
            raise ValueError("Truncated NiryoRobotStatus logs_status")
        (self.logs_status,) = struct.unpack_from("<b", mv, offset)
        offset += 1
        self.logs_status_str, offset = _unpack_string(mv, offset)
        self.logs_message, offset = _unpack_string(mv, offset)
        if offset + 2 > len(mv):
            raise ValueError("Truncated NiryoRobotStatus flags")
        oob, overheat = struct.unpack_from("<BB", mv, offset)
        self.out_of_bounds = bool(oob)
        self.rpi_overheating = bool(overheat)
        return self

    def serialize_numpy(self, buff: BinaryIO, _numpy: Any) -> None:
        self.serialize(buff)

    def deserialize_numpy(self, data: bytes, _numpy: Any) -> Self:
        return self.deserialize(data)
