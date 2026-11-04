#!/usr/bin/env python3
"""Forward namespaced ROS cmd_vel topics from the laptop over Mesh UDP."""

import argparse
import ipaddress
import secrets
import socket
import time
from functools import partial

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

from protocol import NAME_BYTES, pack_command


def parse_destination(value: str):
    if "=" not in value:
        raise argparse.ArgumentTypeError("expected NAME=IP[:PORT]")
    name, address = value.split("=", 1)
    try:
        encoded_name = name.encode("ascii")
    except UnicodeEncodeError as exc:
        raise argparse.ArgumentTypeError("rover name must be ASCII") from exc
    if not encoded_name or len(encoded_name) > NAME_BYTES:
        raise argparse.ArgumentTypeError("rover name must be non-empty ASCII")

    host = address
    port = None
    if address.count(":") == 1:
        host, raw_port = address.rsplit(":", 1)
        try:
            port = int(raw_port)
        except ValueError as exc:
            raise argparse.ArgumentTypeError("port must be an integer") from exc

    try:
        ipaddress.IPv4Address(host)
    except ipaddress.AddressValueError as exc:
        raise argparse.ArgumentTypeError(f"invalid IPv4 address: {host}") from exc
    if port is not None and not 1 <= port <= 65535:
        raise argparse.ArgumentTypeError("port must be in 1..65535")
    return name, host, port


class MeshCmdVelSender(Node):
    def __init__(self, bind_ip: str, default_port: int, destinations):
        super().__init__("mesh_cmd_vel_sender")
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((bind_ip, 0))
        self.session = secrets.randbits(32)
        self.destinations = {}
        self.sequences = {}
        self.sent_counts = {}
        self.last_error_log = {}
        self.command_subscriptions = []

        for name, host, port in destinations:
            if name in self.destinations:
                raise ValueError(f"duplicate rover: {name}")
            destination = (host, port or default_port)
            self.destinations[name] = destination
            self.sequences[name] = 0
            self.sent_counts[name] = 0
            topic = f"/{name}/cmd_vel"
            self.command_subscriptions.append(
                self.create_subscription(
                    Twist,
                    topic,
                    partial(self.on_command, name),
                    10,
                )
            )
            self.get_logger().info(
                f"Forwarding {topic} -> udp://{destination[0]}:{destination[1]}"
            )

        self.create_timer(5.0, self.log_stats)
        local_ip, local_port = self.sock.getsockname()
        self.get_logger().info(
            f"Mesh sender session={self.session}, UDP source={local_ip}:{local_port}"
        )

    def send(self, rover: str, linear_x: float, angular_z: float):
        sequence = self.sequences[rover]
        packet = pack_command(
            rover,
            self.session,
            sequence,
            linear_x,
            angular_z,
        )
        self.sequences[rover] = (sequence + 1) & 0xFFFFFFFF
        try:
            self.sock.sendto(packet, self.destinations[rover])
            self.sent_counts[rover] += 1
        except OSError as exc:
            now = time.monotonic()
            if now - self.last_error_log.get(rover, 0.0) >= 1.0:
                self.get_logger().error(f"UDP send to {rover} failed: {exc}")
                self.last_error_log[rover] = now

    def on_command(self, rover: str, msg: Twist):
        try:
            self.send(rover, float(msg.linear.x), float(msg.angular.z))
        except ValueError as exc:
            self.get_logger().error(f"Dropping invalid {rover} cmd_vel: {exc}")
            self.send(rover, 0.0, 0.0)

    def log_stats(self):
        summary = ", ".join(
            f"{name}={self.sent_counts[name]}" for name in self.destinations
        )
        self.get_logger().info(f"UDP packets sent: {summary}")

    def send_stop_burst(self):
        for _ in range(3):
            for rover in self.destinations:
                self.send(rover, 0.0, 0.0)

    def close(self):
        self.sock.close()


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--bind-ip",
        default="0.0.0.0",
        help="Laptop Mesh IPv4 address; routing is automatic when omitted",
    )
    parser.add_argument("--port", type=int, default=42000)
    parser.add_argument(
        "--rover",
        action="append",
        required=True,
        type=parse_destination,
        metavar="NAME=IP[:PORT]",
    )
    args, ros_args = parser.parse_known_args()
    try:
        ipaddress.IPv4Address(args.bind_ip)
    except ipaddress.AddressValueError as exc:
        parser.error(f"invalid --bind-ip: {exc}")
    if not 1 <= args.port <= 65535:
        parser.error("--port must be in 1..65535")
    return args, ros_args


def main():
    args, ros_args = parse_args()
    rclpy.init(args=ros_args)
    node = MeshCmdVelSender(args.bind_ip, args.port, args.rover)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.send_stop_burst()
        node.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
