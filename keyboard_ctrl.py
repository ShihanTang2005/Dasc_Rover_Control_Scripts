#!/usr/bin/env python3
"""ROS 2 Galactic terminal Twist teleop. No pygame, GUI or px4_msgs needed.

Hold W/S/A/D; terminal key repetition renews a short motion lease. A terminal
cannot report key releases: release stops after --key-timeout, not instantly.
Vehicle-side timeout is still required. Space stops; numbers switch and stop.
O toggles PID targets / direct open-loop cmd_vel. Stop PID before direct use.
"""
import argparse
import math
import os
import select
import signal
import sys
import termios
import time
import tty


class Motion:
    def __init__(self, count, speed, turn, timeout, direct=False):
        self.count, self.speed, self.turn, self.timeout = count, speed, turn, timeout
        self.selected = 0
        self.v = self.w = 0.0
        self.until = 0.0
        self.direct = direct
        self.last_mode_key = float("-inf")

    def stop(self):
        self.v = self.w = self.until = 0.0

    def key(self, key, now):
        key = key.lower()
        if key in "123456789" and int(key) <= self.count:
            self.stop()
            self.selected = int(key) - 1
        elif key == " ":
            self.stop()
        elif key in ("w", "s", "a", "d"):
            self.v, self.w = {
                "w": (self.speed, 0.0), "s": (-self.speed, 0.0),
                "a": (0.0, self.turn), "d": (0.0, -self.turn),
            }[key]
            self.until = now + self.timeout

    def toggle_mode(self, now):
        self.stop()
        # Cover the initial terminal repeat delay as well as fast repeats.
        # Wait for one quiet second before accepting another toggle.
        if now - self.last_mode_key > 1.0:
            self.direct = not self.direct
        self.last_mode_key = now

    def value(self, now):
        if now >= self.until:
            self.stop()
        return self.v, self.w


def positive(value):
    value = float(value)
    if not math.isfinite(value) or not 0.0 < value <= 1.0:
        raise argparse.ArgumentTypeError("must be finite, greater than 0 and at most 1")
    return value


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--topics", nargs="+", default=[
        "/roverpi1/cmd_vel_target",
        "/roverpi2/cmd_vel_target",
        "/roverpi3/cmd_vel_target",
    ], help="velocity-controller target topics; number keys select by list order")
    parser.add_argument("--direct-topics", nargs="+",
                        help="corresponding open-loop topics; inferred from cmd_vel_target by default")
    parser.add_argument("--direct", action="store_true",
                        help="start in open-loop mode, publishing directly to cmd_vel (no PID/Vicon)")
    parser.add_argument("--speed", type=positive, default=1.20, help="linear speed in m/s")
    parser.add_argument("--turn", type=positive, default=1.30, help="angular speed in rad/s")
    parser.add_argument("--key-timeout", type=positive, default=0.25,
                        help="seconds since last motion key before zero command")
    parser.add_argument("--sync", action="store_true",
                        help="publish only to the selected rover; rovers running the bridge "
                             "with sync_enabled re-broadcast its commands and the rest follow")
    args = parser.parse_args()
    if not sys.stdin.isatty():
        parser.error("requires an interactive terminal: use docker exec -it")
    if not 1 <= len(args.topics) <= 9 or len(set(args.topics)) != len(args.topics):
        parser.error("provide 1 to 9 distinct topics")
    if any(not topic.startswith("/") for topic in args.topics):
        parser.error("use absolute topic names starting with /")
    if args.direct_topics is None:
        if any(not topic.endswith("/cmd_vel_target") for topic in args.topics):
            parser.error("custom --topics require matching --direct-topics")
        args.direct_topics = [topic[:-len("_target")] for topic in args.topics]
    if (len(args.direct_topics) != len(args.topics)
            or any(not topic.startswith("/") for topic in args.direct_topics)
            or len(set(args.topics + args.direct_topics)) != 2 * len(args.topics)):
        parser.error("--direct-topics must match --topics in count and use distinct absolute names")

    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy

    rclpy.init(args=[])
    node = rclpy.create_node("rover_terminal_teleop_%d" % os.getpid())
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.VOLATILE)
    topic_sets = {False: args.topics, True: args.direct_topics}
    publisher_sets = {
        direct: [node.create_publisher(Twist, topic, qos) for topic in topics]
        for direct, topics in topic_sets.items()
    }
    motion = Motion(len(args.topics), args.speed, args.turn, args.key_timeout, args.direct)
    publishers = publisher_sets[motion.direct]
    running = True
    old_term = termios.tcgetattr(sys.stdin.fileno())
    old_handlers = {}

    def request_exit(_signum, _frame):
        nonlocal running
        running = False

    def publish(values, targets=None):
        for i in range(len(publishers)) if targets is None else targets:
            msg = Twist()
            msg.linear.x, msg.angular.z = float(values[i][0]), float(values[i][1])
            publishers[i].publish(msg)

    try:
        for sig in (signal.SIGINT, signal.SIGTERM):
            old_handlers[sig] = signal.signal(sig, request_exit)
        tty.setcbreak(sys.stdin.fileno())
        print("W/S forward/back | A/D rotate | O toggle PID/DIRECT | SPACE stop all | 1..9 select | Q/Ctrl+C exit")
        print("Hold a direction key; release stops after %.2fs. No combined directions."
              % args.key_timeout)
        print("DIRECT needs no PID/Vicon. Stop PID first; another cmd_vel publisher blocks motion.")
        print("Motion allowed when the selected topic has at least one subscriber.")
        for i, topic in enumerate(args.topics, 1):
            print("%d: PID %s | DIRECT %s" % (i, topic, args.direct_topics[i - 1]))
        print("ROS_DOMAIN_ID=%s" % os.environ.get("ROS_DOMAIN_ID", "0 (unset)"))
        print("RMW_IMPLEMENTATION=%s" % rclpy.get_rmw_implementation_identifier())
        if args.sync:
            print("SYNC: only the selected rover is commanded; the others follow its relay.")
        counts = [0] * len(publishers)
        conflicts = [False] * len(publishers)
        last_selected = motion.selected
        next_discovery = next_status = 0.0
        while running and rclpy.ok():
            start = time.monotonic()
            rclpy.spin_once(node, timeout_sec=0.0)
            # Discard queued motion keys when switching/stopping. This prevents
            # old key repeats in the same input batch from moving the new rover.
            data = ""
            if select.select([sys.stdin], [], [], 0)[0]:
                data = os.read(sys.stdin.fileno(), 4096).decode("ascii", "ignore")
            old_mode = motion.direct
            if "q" in data.lower() or "\x03" in data:
                running = False
                motion.stop()
            elif " " in data or "\x1b" in data:
                # Arrow keys use escape sequences; deliberately unsupported.
                motion.stop()
            elif "o" in data.lower():
                # Mode changes discard movement keys in the same input batch.
                motion.toggle_mode(start)
            else:
                switches = [k for k in data if k in "123456789" and int(k) <= len(publishers)]
                if switches:
                    motion.key(switches[-1], start)
                else:
                    for key in data:
                        motion.key(key, start)
            if motion.direct != old_mode:
                publish([(0.0, 0.0)] * len(publishers))
                publishers = publisher_sets[motion.direct]
                next_discovery = next_status = 0.0
            topics = topic_sets[motion.direct]
            if start >= next_discovery:
                counts = [publisher.get_subscription_count() for publisher in publishers]
                conflicts = [motion.direct and node.count_publishers(topic) > 1
                             for topic in topics]
                next_discovery = start + 0.20
            if counts[motion.selected] < 1 or conflicts[motion.selected]:
                motion.stop()
            values = [(0.0, 0.0)] * len(publishers)
            values[motion.selected] = motion.value(start)
            if args.sync:
                # Non-selected rovers must get no direct commands, or they would
                # not follow. On a switch, send the old leader one zero so it
                # stops now instead of after its cmd_timeout.
                targets = [motion.selected]
                if last_selected != motion.selected:
                    targets.append(last_selected)
                    last_selected = motion.selected
                publish(values, [i for i in targets if not conflicts[i]])
            else:
                # A conflicting publisher owns that direct topic. Do not add
                # even a continuous stream of zeros which could override it.
                publish(values, [i for i in range(len(publishers)) if not conflicts[i]])
            if start >= next_status:
                v, w = values[motion.selected]
                status = "READY" if counts[motion.selected] >= 1 else "BLOCKED"
                if conflicts[motion.selected]:
                    status = "BLOCKED_OTHER_PUBLISHER (stop PID/other teleop)"
                if args.sync:
                    status += " SYNC"
                sys.stdout.write("\r\033[2K%s | %s | %s | subscribers=%d | v=%+.2f w=%+.2f" %
                                 ("DIRECT" if motion.direct else "PID", topics[motion.selected], status,
                                  counts[motion.selected], v, w))
                sys.stdout.flush()
                next_status = start + 0.20
            time.sleep(max(0.0, 0.05 - (time.monotonic() - start)))
    finally:
        termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, old_term)
        # Best effort exit zeros. Receiver timeout handles process/network loss.
        try:
            if rclpy.ok():
                for _ in range(6):
                    publish([(0.0, 0.0)] * len(publishers))
                    time.sleep(0.05)
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            for sig, handler in old_handlers.items():
                signal.signal(sig, handler)
            print("\nStopped. Terminal restored.")


if __name__ == "__main__":
    main()
