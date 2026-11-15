#!/usr/bin/env python3
"""Check the Vicon interface, repair only its IPv4 host route, and probe TCP.

No ROS dependencies. Route changes require NET_ADMIN; checks need no route
administration privileges when the existing route is already correct.
"""
import argparse
import fcntl
import ipaddress
import json
from pathlib import Path
import shutil
import socket
import struct
import subprocess
import sys


class NetworkError(RuntimeError):
    pass


def interface_address(interface):
    encoded = interface.encode("ascii")
    if not encoded or len(encoded) >= 16:
        raise NetworkError("Invalid IPv4 interface name: %r" % interface)
    request = struct.pack("256s", encoded)
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            address = socket.inet_ntoa(fcntl.ioctl(sock.fileno(), 0x8915, request)[20:24])
            netmask = socket.inet_ntoa(fcntl.ioctl(sock.fileno(), 0x891b, request)[20:24])
    except OSError as exc:
        raise NetworkError("Interface %s has no usable IPv4 address: %s" % (interface, exc)) from exc
    return ipaddress.IPv4Interface("%s/%s" % (address, netmask))


def kernel_routes():
    """Read Linux main-table IPv4 routes; also works without iproute2."""
    routes = []
    for line in Path("/proc/net/route").read_text().splitlines()[1:]:
        fields = line.split()
        if len(fields) < 8 or not int(fields[3], 16) & 1:
            continue
        def address(value):
            return int(ipaddress.IPv4Address(struct.pack("<I", int(value, 16))))
        routes.append({"interface": fields[0], "destination": address(fields[1]),
                       "gateway": address(fields[2]), "mask": address(fields[7]),
                       "metric": int(fields[6])})
    return routes


def current_route(host, ip_tool):
    if ip_tool:
        result = subprocess.run([ip_tool, "-j", "-4", "route", "get", host],
                                capture_output=True, text=True, timeout=5)
        if result.returncode:
            return None, None
        rows = json.loads(result.stdout)
        return ((rows[0].get("dev"), rows[0].get("prefsrc", rows[0].get("src")))
                if rows else (None, None))
    destination = int(ipaddress.IPv4Address(host))
    matches = [row for row in kernel_routes()
               if destination & row["mask"] == row["destination"]]
    best = min(matches, key=lambda row: (-bin(row["mask"]).count("1"), row["metric"])) if matches else None
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.connect((host, 801))
            source = sock.getsockname()[0]
    except OSError:
        source = None
    return (best["interface"] if best else None), source


def run_route(command):
    try:
        result = subprocess.run(command, capture_output=True, text=True, timeout=5)
    except (OSError, subprocess.SubprocessError) as exc:
        raise NetworkError("Could not execute route change %r: %s" % (command, exc)) from exc
    if result.returncode:
        raise NetworkError("Route change failed: %s. %s. Route repair requires NET_ADMIN "
                           "in the network namespace used by Vicon; configure the host route "
                           "on the host if the container lacks that capability." %
                           (" ".join(command), result.stderr.strip() or result.stdout.strip()))


def legacy_command(tool, action, host, row):
    command = [tool, action, "-host", host]
    if row["gateway"]:
        command += ["gw", str(ipaddress.IPv4Address(row["gateway"]))]
    command += ["metric", str(row["metric"]), "dev", row["interface"]]
    return command


def repair_route(host, interface, source, ip_tool, route_tool):
    if ip_tool:
        run_route([ip_tool, "-4", "route", "replace", host + "/32", "dev", interface, "src", source])
        return
    if not route_tool:
        raise NetworkError("Route repair needs ip (iproute2) or route (net-tools)")
    # net-tools has no replace operation. Replace only matching /32 entries;
    # save enough information to restore them if adding the new route fails.
    destination = int(ipaddress.IPv4Address(host))
    old = [row for row in kernel_routes()
           if row["mask"] == 0xffffffff and row["destination"] == destination]
    removed = []
    try:
        for row in old:
            run_route(legacy_command(route_tool, "del", host, row))
            removed.append(row)
        run_route([route_tool, "add", "-host", host, "dev", interface])
    except NetworkError as exc:
        errors = []
        for row in removed:
            try:
                run_route(legacy_command(route_tool, "add", host, row))
            except NetworkError as rollback_error:
                errors.append(str(rollback_error))
        if errors:
            raise NetworkError("%s; restoring the previous host route also failed: %s" %
                               (exc, "; ".join(errors))) from exc
        raise


def endpoint(host, port):
    if ":" in host:
        host, raw_port = host.rsplit(":", 1)
        port = int(raw_port)
    if not host or not 1 <= port <= 65535:
        raise NetworkError("Invalid Vicon IPv4 host/port")
    return socket.gethostbyname(host), port


def check_network(host, port, interface, mode="fix", timeout=3.0):
    host, port = endpoint(host, port)
    local = interface_address(interface)
    if local.ip.is_unspecified or local.ip.is_loopback or ipaddress.IPv4Address(host) == local.ip:
        raise NetworkError("Vicon must be a remote host on the selected lab interface")
    ip_tool = shutil.which("ip")
    route_tool = shutil.which("route")
    before = current_route(host, ip_tool)
    if before != (interface, str(local.ip)):
        print("Vicon route mismatch: %s uses %s, source %s; expected %s, source %s" %
              (host, before[0], before[1], interface, local.ip), flush=True)
        if mode == "check":
            raise NetworkError("Route check failed; use VICON_ROUTE_MODE=fix or configure its /32 host route")
        if ipaddress.IPv4Address(host) not in local.network:
            raise NetworkError("Vicon %s is outside %s on %s; configure a gateway route explicitly" %
                               (host, local.network, interface))
        repair_route(host, interface, str(local.ip), ip_tool, route_tool)
        after = current_route(host, ip_tool)
        if after != (interface, str(local.ip)):
            raise NetworkError("Route verification failed after repair: interface=%s, source=%s" % after)
        print("Vicon /32 host route repaired", flush=True)
    # This probe is deliberately NOT bound to the desired interface: it must
    # exercise the ordinary route that the Vicon SDK will actually use.
    try:
        with socket.create_connection((host, port), timeout=timeout) as sock:
            actual_source = sock.getsockname()[0]
            if actual_source != str(local.ip):
                raise NetworkError("Vicon TCP used unexpected source %s" % actual_source)
    except OSError as exc:
        raise NetworkError("Vicon TCP %s:%d via %s (%s) is unavailable: %s" %
                           (host, port, interface, local.ip, exc)) from exc
    print("Vicon TCP OK: %s:%d via %s, source %s" % (host, port, interface, local.ip), flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="192.168.1.115")
    parser.add_argument("--port", type=int, default=801)
    parser.add_argument("--interface", default="wlo1")
    parser.add_argument("--route-mode", choices=("fix", "check"), default="fix")
    args = parser.parse_args()
    try:
        check_network(args.host, args.port, args.interface, args.route_mode)
    except (NetworkError, OSError, ValueError, subprocess.SubprocessError) as exc:
        print("Vicon preflight failed: %s" % exc, file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
