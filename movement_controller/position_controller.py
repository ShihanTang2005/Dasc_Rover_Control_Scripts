#!/usr/bin/env python3
"""Drive to PoseStamped goals using Odometry feedback.

Default: position P controller -> cmd_vel_target -> existing velocity PID.
--direct: position P controller -> cmd_vel, with the velocity PID stopped.
Coordinates are meters in --frame (default map). No TF or obstacle avoidance.
Subscribe to /<rover>/goal_pose; wait stopped until a goal arrives. Optional
--x/--y provides an initial goal. Later messages replace the active goal.
The math controller is importable without ROS for offline simulation.
"""
import argparse
from dataclasses import dataclass
import math
import signal
import time


def wrap_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def limit(value, magnitude):
    return max(-magnitude, min(magnitude, value))


@dataclass(frozen=True)
class Settings:
    distance_gain: float = 0.6
    heading_gain: float = 1.5
    max_speed: float = 0.3
    max_turn: float = 0.8
    acceleration: float = 0.3
    angular_acceleration: float = 1.5
    position_tolerance: float = 0.05
    yaw_tolerance: float = math.radians(5.0)
    rotate_threshold: float = math.radians(45.0)
    pose_timeout: float = 0.5
    settle_time: float = 0.5
    stopped_speed: float = 0.03
    stopped_turn: float = 0.08

    def __post_init__(self):
        for name, value in vars(self).items():
            if not math.isfinite(value) or value <= 0.0:
                raise ValueError("%s must be finite and positive" % name)
        if self.rotate_threshold >= math.pi / 2:
            raise ValueError("rotate_threshold must be less than 90 degrees")
        if self.yaw_tolerance >= math.pi:
            raise ValueError("yaw_tolerance must be less than 180 degrees")


@dataclass(frozen=True)
class Command:
    linear: float
    angular: float
    state: str
    distance: float = float("nan")
    heading_error: float = float("nan")


class PositionControl:
    def __init__(self, x=None, y=None, yaw=None, settings=None):
        self.goal = None
        self.settings = settings or Settings()
        self.pose = None
        self.pose_time = None
        self.previous_time = None
        self.linear = self.angular = 0.0
        self.position_acquired = False
        self.settled_since = None
        self.reached = False
        if x is not None or y is not None:
            self.set_goal(x, y, yaw)

    def reset_goal_state(self):
        self.previous_time = None
        self.linear = self.angular = 0.0
        self.position_acquired = False
        self.settled_since = None
        self.reached = False

    def set_goal(self, x, y, yaw=None):
        if x is None or y is None or not all(
                math.isfinite(v) for v in (x, y) + (() if yaw is None else (yaw,))):
            raise ValueError("goal coordinates and yaw must be finite")
        goal = (x, y, None if yaw is None else wrap_angle(yaw))
        if goal == self.goal:
            return False  # Repeated goals must not continuously reset/stop tracking.
        self.goal = goal
        self.reset_goal_state()
        return True

    def clear_goal(self):
        self.goal = None
        self.reset_goal_state()

    def set_pose(self, x, y, yaw, linear, angular, sample_time):
        if not all(math.isfinite(v) for v in (x, y, yaw, linear, angular, sample_time)):
            self.invalidate_pose()
            return False
        self.pose = (x, y, wrap_angle(yaw), linear, angular)
        self.pose_time = sample_time
        return True

    def invalidate_pose(self):
        self.pose = self.pose_time = None

    def stop(self, now, state, distance=float("nan"), heading=float("nan")):
        self.linear = self.angular = 0.0
        self.previous_time = now
        self.settled_since = None
        return Command(0.0, 0.0, state, distance, heading)

    def step(self, now, blocked=None):
        cfg = self.settings
        if blocked:
            return self.stop(now, blocked)
        if self.goal is None:
            return self.stop(now, "WAITING_FOR_GOAL")
        if self.pose is None:
            return self.stop(now, "WAITING_FOR_ODOMETRY")
        age = now - self.pose_time
        if age < -0.1 or age > cfg.pose_timeout:
            return self.stop(now, "ODOMETRY_STALE")
        x, y, yaw, actual_v, actual_w = self.pose
        gx, gy, goal_yaw = self.goal
        distance = math.hypot(gx - x, gy - y)
        heading = wrap_angle(math.atan2(gy - y, gx - x) - yaw)
        if self.reached:
            return self.stop(now, "REACHED", distance, heading)
        dt = 1.0 / 30 if self.previous_time is None else max(0.0, min(0.1, now - self.previous_time))
        self.previous_time = now

        if distance <= cfg.position_tolerance:
            self.position_acquired = True
        elif distance > 1.5 * cfg.position_tolerance:
            self.position_acquired = False
        elif (self.position_acquired and
              (goal_yaw is None or abs(wrap_angle(goal_yaw - yaw)) <= cfg.yaw_tolerance)):
            # Finish final rotation without chattering at the XY boundary,
            # but reacquire XY if rotation/drift left us outside tolerance.
            self.position_acquired = False

        desired_v = desired_w = 0.0
        if self.position_acquired:
            # No forward motion while adjusting the final orientation.
            self.linear = 0.0
            heading = 0.0 if goal_yaw is None else wrap_angle(goal_yaw - yaw)
            if abs(heading) > cfg.yaw_tolerance:
                state = "FINAL_YAW"
                desired_w = limit(cfg.heading_gain * heading, cfg.max_turn)
                self.settled_since = None
            else:
                self.angular = 0.0
                state = "SETTLING"
                if abs(actual_v) <= cfg.stopped_speed and abs(actual_w) <= cfg.stopped_turn:
                    if self.settled_since is None:
                        self.settled_since = now
                    if now - self.settled_since >= cfg.settle_time:
                        self.reached = True
                        state = "REACHED"
                else:
                    self.settled_since = None
        else:
            self.settled_since = None
            desired_w = limit(cfg.heading_gain * heading, cfg.max_turn)
            if abs(heading) >= cfg.rotate_threshold:
                state = "TURN_TO_GOAL"
                self.linear = 0.0
            else:
                state = "DRIVE_TO_GOAL"
                desired_v = min(cfg.max_speed,
                                cfg.distance_gain * distance * math.cos(heading),
                                math.sqrt(2.0 * cfg.acceleration * distance))

        self.linear += limit(desired_v - self.linear, cfg.acceleration * dt)
        self.angular += limit(desired_w - self.angular, cfg.angular_acceleration * dt)
        return Command(self.linear, self.angular, state, distance, heading)


def yaw_from_quaternion(q):
    if not all(math.isfinite(v) for v in (q.x, q.y, q.z, q.w)):
        raise ValueError("nonfinite quaternion")
    norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
    if not math.isfinite(norm) or norm < 1.0e-6:
        raise ValueError("invalid quaternion")
    qx, qy, qz, qw = (v / norm for v in (q.x, q.y, q.z, q.w))
    return math.atan2(2.0 * (qw*qz + qx*qy), 1.0 - 2.0 * (qy*qy + qz*qz))


def pose_from_odometry(msg):
    """Validate and normalize the quaternion before extracting planar yaw."""
    p = msg.pose.pose.position
    if not all(math.isfinite(v) for v in (
            p.x, p.y, msg.twist.twist.linear.x, msg.twist.twist.angular.z)):
        raise ValueError("nonfinite odometry")
    yaw = yaw_from_quaternion(msg.pose.pose.orientation)
    return p.x, p.y, yaw, msg.twist.twist.linear.x, msg.twist.twist.angular.z


def goal_from_pose(msg, frame, ignore_yaw=False):
    if msg.header.frame_id != frame:
        raise ValueError("goal frame %r != controller frame %r" % (msg.header.frame_id, frame))
    p = msg.pose.position
    if not all(math.isfinite(v) for v in (p.x, p.y, p.z)):
        raise ValueError("nonfinite goal position")
    yaw = None if ignore_yaw else yaw_from_quaternion(msg.pose.orientation)
    return p.x, p.y, yaw


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--rover", choices=("roverpi1", "roverpi2", "roverpi3"), default="roverpi1")
    parser.add_argument("--x", type=float, help="optional initial absolute goal X in meters; requires --y")
    parser.add_argument("--y", type=float, help="optional initial absolute goal Y in meters; requires --x")
    parser.add_argument("--yaw-deg", type=float, help="optional final yaw in degrees in the same frame")
    parser.add_argument("--goal-topic", help="PoseStamped goals; default: /<rover>/goal_pose")
    parser.add_argument("--ignore-goal-yaw", action="store_true",
                        help="use only goal XY, ignoring PoseStamped orientation")
    parser.add_argument("--frame", default="map", help="goal/odometry frame; no TF conversion")
    parser.add_argument("--odom-topic", help="default: /<rover>/ekf_odom; other localization is supported")
    parser.add_argument("--direct", action="store_true", help="publish cmd_vel directly; stop velocity PID first")
    parser.add_argument("--max-speed", type=float, default=0.3, help="m/s")
    parser.add_argument("--max-turn", type=float, default=0.8, help="rad/s")
    parser.add_argument("--distance-gain", type=float, default=0.6)
    parser.add_argument("--heading-gain", type=float, default=1.5)
    parser.add_argument("--acceleration", type=float, default=0.3, help="m/s^2")
    parser.add_argument("--angular-acceleration", type=float, default=1.5, help="rad/s^2")
    parser.add_argument("--position-tolerance", type=float, default=0.05, help="meters")
    parser.add_argument("--yaw-tolerance-deg", type=float, default=5.0)
    parser.add_argument("--rotate-threshold-deg", type=float, default=45.0)
    parser.add_argument("--pose-timeout", type=float, default=0.5, help="seconds")
    parser.add_argument("--settle-time", type=float, default=0.5, help="seconds stopped before latching REACHED")
    args, ros_args = parser.parse_known_args(argv)
    if (args.x is None) != (args.y is None):
        parser.error("--x and --y must be provided together")
    if args.yaw_deg is not None and args.x is None:
        parser.error("--yaw-deg requires an initial --x/--y goal")
    try:
        args.settings = Settings(
            distance_gain=args.distance_gain, heading_gain=args.heading_gain,
            max_speed=args.max_speed, max_turn=args.max_turn,
            acceleration=args.acceleration, angular_acceleration=args.angular_acceleration,
            position_tolerance=args.position_tolerance,
            yaw_tolerance=math.radians(args.yaw_tolerance_deg),
            rotate_threshold=math.radians(args.rotate_threshold_deg),
            pose_timeout=args.pose_timeout, settle_time=args.settle_time)
        yaw = None if args.yaw_deg is None else math.radians(args.yaw_deg)
        args.control = PositionControl(args.x, args.y, yaw, args.settings)
    except ValueError as exc:
        parser.error(str(exc))
    if not args.frame:
        parser.error("--frame must not be empty")
    args.odom_topic = args.odom_topic or "/%s/ekf_odom" % args.rover
    args.goal_topic = args.goal_topic or "/%s/goal_pose" % args.rover
    if not args.odom_topic.startswith("/"):
        parser.error("--odom-topic must be absolute")
    if not args.goal_topic.startswith("/"):
        parser.error("--goal-topic must be absolute")
    return args, ros_args


def create_ros_node(args):
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import Twist, PoseStamped
    from nav_msgs.msg import Odometry

    class PositionController(Node):
        def __init__(self):
            super().__init__(args.rover + "_position_controller")
            self.control = args.control
            self.output_topic = "/%s/%s" % (args.rover, "cmd_vel" if args.direct else "cmd_vel_target")
            self.publisher = self.create_publisher(Twist, self.output_topic, 10)
            # Best effort accepts both reliable EKF and best-effort odometry sources.
            self.subscription = self.create_subscription(
                Odometry, args.odom_topic, self.on_odometry, qos_profile_sensor_data)
            # Volatile/default QoS: a new controller waits for a new click,
            # rather than executing a cached goal from a previous session.
            self.goal_subscription = self.create_subscription(
                PoseStamped, args.goal_topic, self.on_goal, 1)
            self.timer = self.create_timer(1.0 / 30.0, self.tick)
            self.last_log_time = float("-inf")
            self.last_state = None
            self.get_logger().info(
                "Initial goal=%s; PoseStamped goals=%s, frame=%s; %s -> %s (%s)" %
                (self.control.goal, args.goal_topic, args.frame, args.odom_topic,
                 self.output_topic, "DIRECT" if args.direct else "VELOCITY_PID"))

        def on_goal(self, msg):
            try:
                goal = goal_from_pose(msg, args.frame, args.ignore_goal_yaw)
            except ValueError as exc:
                self.control.clear_goal()
                self.publish()
                self.get_logger().warn("Rejected goal; stopped and cleared active goal: %s" % exc)
                return
            if self.control.set_goal(*goal):
                self.publish()  # Stop/reset the inner velocity PID before retargeting.
                self.get_logger().info("New goal: x=%.3f y=%.3f yaw=%s" %
                                       (goal[0], goal[1], "ignored" if goal[2] is None else
                                        "%.1f deg" % math.degrees(goal[2])))

        def on_odometry(self, msg):
            try:
                if msg.header.frame_id != args.frame:
                    raise ValueError("odometry frame %r != goal frame %r" %
                                     (msg.header.frame_id, args.frame))
                stamp_ns = msg.header.stamp.sec * 1000000000 + msg.header.stamp.nanosec
                age = (self.get_clock().now().nanoseconds - stamp_ns) * 1.0e-9
                if stamp_ns <= 0 or age < -0.1 or age > args.pose_timeout:
                    raise ValueError("odometry source timestamp is missing, stale or in the future")
                pose = pose_from_odometry(msg)
                self.control.set_pose(*pose, sample_time=time.monotonic() - max(0.0, age))
            except ValueError as exc:
                self.control.invalidate_pose()
                self.get_logger().warn(str(exc), throttle_duration_sec=1.0)

        def publish(self, linear=0.0, angular=0.0):
            msg = Twist()
            msg.linear.x, msg.angular.z = float(linear), float(angular)
            self.publisher.publish(msg)

        def tick(self):
            now = time.monotonic()
            # Includes this node's publisher. Never compete with a keyboard/PID.
            conflict = self.count_publishers(self.output_topic) > 1
            blocked = ("OTHER_PUBLISHER_STOP_KEYBOARD_OR_PID" if conflict else
                       "WAITING_FOR_SUBSCRIBER" if self.publisher.get_subscription_count() < 1 else None)
            command = self.control.step(now, blocked)
            if not conflict:
                self.publish(command.linear, command.angular)
            elif self.last_state != command.state:
                self.publish()  # One stop on losing control, not a competing zero stream.
            if command.state != self.last_state or now - self.last_log_time >= 1.0:
                self.get_logger().info(
                    "%s | distance=%.3f m heading=%+.1f deg | v=%+.3f w=%+.3f" %
                    (command.state, command.distance, math.degrees(command.heading_error),
                     command.linear, command.angular))
                self.last_log_time = now
            self.last_state = command.state

    return PositionController()


def main():
    args, ros_args = parse_args()
    import rclpy
    rclpy.init(args=ros_args)
    node = create_ros_node(args)
    running = True

    def stop_signal(_signum, _frame):
        nonlocal running
        running = False

    old_handlers = {sig: signal.signal(sig, stop_signal) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        while running and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.05)
    finally:
        if rclpy.ok():
            node.timer.cancel()
            for _ in range(6):
                node.publish()
                time.sleep(0.05)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for sig, handler in old_handlers.items():
            signal.signal(sig, handler)


if __name__ == "__main__":
    main()
