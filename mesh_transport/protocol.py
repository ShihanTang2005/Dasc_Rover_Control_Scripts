"""Small, ROS-independent wire format for Mesh cmd_vel forwarding."""

import math
import struct
from dataclasses import dataclass


MAGIC = b"MCV1"
NAME_BYTES = 16
PACKET = struct.Struct(f"!4sII{NAME_BYTES}sdd")


@dataclass(frozen=True)
class CommandPacket:
    rover: str
    session: int
    sequence: int
    linear_x: float
    angular_z: float


def pack_command(
    rover: str,
    session: int,
    sequence: int,
    linear_x: float,
    angular_z: float,
) -> bytes:
    name = rover.encode("ascii")
    if not name or len(name) > NAME_BYTES:
        raise ValueError(f"invalid rover name: {rover!r}")
    if not math.isfinite(linear_x) or not math.isfinite(angular_z):
        raise ValueError("cmd_vel values must be finite")

    return PACKET.pack(
        MAGIC,
        session & 0xFFFFFFFF,
        sequence & 0xFFFFFFFF,
        name.ljust(NAME_BYTES, b"\0"),
        float(linear_x),
        float(angular_z),
    )


def unpack_command(data: bytes) -> CommandPacket:
    if len(data) != PACKET.size:
        raise ValueError(f"bad packet size: {len(data)}")

    magic, session, sequence, raw_name, linear_x, angular_z = PACKET.unpack(data)
    if magic != MAGIC:
        raise ValueError("bad packet magic/version")

    try:
        rover = raw_name.split(b"\0", 1)[0].decode("ascii")
    except UnicodeDecodeError as exc:
        raise ValueError("rover name is not ASCII") from exc

    if not rover:
        raise ValueError("empty rover name")
    if not math.isfinite(linear_x) or not math.isfinite(angular_z):
        raise ValueError("cmd_vel values must be finite")

    return CommandPacket(rover, session, sequence, linear_x, angular_z)
