#!/usr/bin/env python3
"""Display the measured field, rover poses and goal points in RViz.

One file contains the corner data, ROS marker publisher and generated RViz
configuration. Run in a sourced ROS 2 terminal. RViz publishes goal requests,
while the position controller publishes the velocity commands.
Goals can be supplied with --goal ROVER X Y, received on /ROVER/goal_pose,
or set with RViz's 2D Goal Pose tool. The tool publishes /ROVER/goal_pose;
a running position controller will drive the selected rover to that goal.
"""
import argparse
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import tempfile
import time


FRAME = "map"
MARKER_TOPIC = "/field_visualization/markers"
PREVIEW_TOPIC = "/field_visualization/goal_preview"
ROVERS = ("roverpi1", "roverpi2", "roverpi3")
# Measured rover-center positions, in meters. Preserve the actual quadrilateral.
CORNERS = (
    ("A / upper left", 2.2601914668383234, -2.005642096052444),
    ("B / lower left", 2.2601914668383234, 1.4375395046349477),
    ("C / lower right", -2.500437518529558, 1.4375395046349477),
    ("D / upper right", -2.500437518529558, -2.005642096052444),
)
COLORS = {"roverpi1": (0.20, 0.75, 1.00, 1.0),
          "roverpi2": (1.00, 0.50, 0.15, 1.0),
          "roverpi3": (0.70, 0.45, 1.00, 1.0)}
GRAY = (0.48, 0.50, 0.55, 0.85)


def field_geometry():
    points = [(x, y) for _, x, y in CORNERS]
    area = abs(sum(points[i][0]*points[(i+1) % 4][1] - points[(i+1) % 4][0]*points[i][1]
                   for i in range(4))) / 2.0
    edges = [math.hypot(points[(i+1) % 4][0]-x, points[(i+1) % 4][1]-y)
             for i, (x, y) in enumerate(points)]
    return area, edges


def inside_field(x, y):
    """Convex quadrilateral membership, including its boundary."""
    cross = []
    for i, (_, ax, ay) in enumerate(CORNERS):
        _, bx, by = CORNERS[(i+1) % 4]
        cross.append((bx-ax)*(y-ay) - (by-ay)*(x-ax))
    return min(cross) >= -1.e-9 or max(cross) <= 1.e-9


class FieldScene:
    def __init__(self, stale_after=0.5, goal_rover="roverpi1"):
        self.stale_after = stale_after
        self.goal_rover = goal_rover
        self.poses = {}
        self.errors = {}
        self.goals = {}

    def set_goal(self, rover, x, y, source="CLI"):
        if rover not in ROVERS or not all(math.isfinite(v) for v in (x, y)):
            raise ValueError("goal must have a known rover and finite XY coordinates")
        self.goals[rover] = (float(x), float(y), source)

    def receive_goal(self, rover, msg, source):
        if msg.header.frame_id != FRAME:
            raise ValueError("goal frame must be map; no TF conversion is applied")
        self.set_goal(rover, msg.pose.position.x, msg.pose.position.y, source)

    def receive_odometry(self, rover, msg, ros_now_ns, monotonic_now):
        try:
            if msg.header.frame_id != FRAME:
                raise ValueError("frame mismatch: %s" % msg.header.frame_id)
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            if not all(math.isfinite(v) for v in (p.x, p.y, q.x, q.y, q.z, q.w)):
                raise ValueError("invalid pose")
            norm = math.sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w)
            if not math.isfinite(norm) or norm < 1.e-6:
                raise ValueError("invalid quaternion")
            stamp_ns = msg.header.stamp.sec*1000000000 + msg.header.stamp.nanosec
            age = (ros_now_ns-stamp_ns)*1.e-9
            if stamp_ns <= 0 or age < -0.1 or age > self.stale_after:
                raise ValueError("stale/invalid timestamp")
            self.poses[rover] = (float(p.x), float(p.y),
                                 tuple(v/norm for v in (q.x, q.y, q.z, q.w)),
                                 monotonic_now-max(0., age))
            self.errors.pop(rover, None)
            return True
        except ValueError as exc:
            self.errors[rover] = str(exc)
            return False

    def fresh(self, rover, now):
        return (rover in self.poses and rover not in self.errors
                and 0. <= now-self.poses[rover][3] <= self.stale_after)

    def markers(self, stamp, now):
        from geometry_msgs.msg import Point
        from visualization_msgs.msg import Marker, MarkerArray
        result = MarkerArray()

        # Explicitly remove earlier persistent labels/fill when an existing
        # RViz window is reused, including subscribers that reconnect later.
        obsolete = [("field", i) for i in (1, 2, 3)]
        obsolete += [(ns, i) for ns in ("corners", "corner_labels", "edge_labels") for i in range(4)]
        obsolete += [("status", i) for i in range(len(ROVERS))]
        obsolete += [(rover, 2) for rover in ROVERS]
        obsolete += [(rover+"_goal", i) for rover in ROVERS for i in (1, 2)]
        for namespace, ident in obsolete:
            marker = Marker()
            marker.header.frame_id, marker.header.stamp = FRAME, stamp
            marker.ns, marker.id, marker.action = namespace, ident, Marker.DELETE
            result.markers.append(marker)

        def add(ns, ident, kind, x=0., y=0., z=0.04, scale=(0.1, 0.1, 0.1),
                color=(1., 1., 1., 1.), points=None, quaternion=None, dynamic=False):
            marker = Marker()
            marker.header.frame_id, marker.header.stamp = FRAME, stamp
            marker.ns, marker.id, marker.type, marker.action = ns, ident, kind, Marker.ADD
            marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = float(x), float(y), float(z)
            q = quaternion or (0., 0., 0., 1.)
            marker.pose.orientation.x, marker.pose.orientation.y, marker.pose.orientation.z, marker.pose.orientation.w = q
            marker.scale.x, marker.scale.y, marker.scale.z = (float(v) for v in scale)
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
            if points is not None:
                marker.points = [Point(x=float(px), y=float(py), z=float(pz)) for px, py, pz in points]
            if dynamic:
                marker.lifetime.sec = 2  # Do not leave live-looking rover poses after publisher loss.
            result.markers.append(marker)

        polygon = [(x, y, 0.025) for _, x, y in CORNERS]
        add("field", 0, Marker.LINE_STRIP, scale=(0.035, 1., 1.),
            color=(0.30, 1., 0.65, 1.), points=polygon+[polygon[0]])
        for rover in ROVERS:
            fresh = self.fresh(rover, now)
            color = COLORS[rover] if fresh else GRAY
            pose = self.poses.get(rover)
            if pose is not None:
                x, y, q, _ = pose
                add(rover, 0, Marker.SPHERE, x, y, z=.12, scale=(.18, .18, .18), color=color, dynamic=True)
                add(rover, 1, Marker.ARROW, x, y, z=.14, scale=(.42, .065, .10), color=color,
                    quaternion=q, dynamic=True)
            if rover in self.goals:
                gx, gy, _ = self.goals[rover]
                within = inside_field(gx, gy)
                goal_color = COLORS[rover] if within else (1., .18, .18, 1.)
                add(rover+"_goal", 0, Marker.SPHERE, gx, gy, z=.10,
                    scale=(.20, .20, .20), color=goal_color, dynamic=True)
        return result


def rviz_config(goal_rover="roverpi1"):
    xs, ys = [c[1] for c in CORNERS], [c[2] for c in CORNERS]
    # A pi rotation makes +X point left and +Y down, matching the recorded labels.
    return """Panels:
  - Class: rviz_common/Displays
    Name: Displays
  - Class: rviz_common/Tool Properties
    Name: Tool Properties
    Expanded:
      - /2D Goal Pose1
    Splitter Ratio: 0.5
  - Class: rviz_common/Views
    Name: Views
Visualization Manager:
  Class: ""
  Displays:
    - Class: rviz_default_plugins/MarkerArray
      Name: Field, rovers and goals
      Enabled: true
      Namespaces: {}
      Topic:
        Value: %s
        Reliability Policy: Reliable
        Durability Policy: Transient Local
        History Policy: Keep Last
        Depth: 1
      Value: true
  Enabled: true
  Global Options:
    Fixed Frame: map
    Background Color: 22; 27; 35
    Frame Rate: 30
  Name: root
  Tools:
    - Class: rviz_default_plugins/MoveCamera
    - Class: rviz_default_plugins/Select
    - Class: rviz_default_plugins/FocusCamera
    - Class: rviz_default_plugins/Measure
    - Class: rviz_default_plugins/SetGoal
      Topic: %s
  Views:
    Current:
      Class: rviz_default_plugins/TopDownOrtho
      Name: Field overview
      Angle: 3.141592653589793
      Scale: 110
      X: %s
      Y: %s
      Near Clip Distance: 0.01
      Target Frame: <Fixed Frame>
      Value: TopDownOrtho (rviz_default_plugins)
    Saved: ~
Window Geometry:
  Width: 1400
  Height: 900
  X: 30
  Y: 30
  Hide Left Dock: false
  Hide Right Dock: false
  Tool Properties:
    collapsed: false
""" % (MARKER_TOPIC, "/%s/goal_pose" % goal_rover, (min(xs)+max(xs))/2., (min(ys)+max(ys))/2.)


def create_node(scene):
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
    from geometry_msgs.msg import PoseStamped, TransformStamped
    from nav_msgs.msg import Odometry
    from visualization_msgs.msg import MarkerArray
    from tf2_ros import StaticTransformBroadcaster

    class FieldVisualizer(Node):
        def __init__(self):
            super().__init__("field_visualizer_%d" % os.getpid())
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
            self.publisher = self.create_publisher(MarkerArray, MARKER_TOPIC, qos)
            self.inputs = []
            for rover in ROVERS:
                self.inputs.append(self.create_subscription(
                    Odometry, "/%s/ekf_odom" % rover,
                    lambda msg, r=rover: self.odometry(r, msg), qos_profile_sensor_data))
                self.inputs.append(self.create_subscription(
                    PoseStamped, "/%s/goal_pose" % rover,
                    lambda msg, r=rover: self.goal(r, msg, "goal_pose"), 10))
            self.inputs.append(self.create_subscription(
                PoseStamped, PREVIEW_TOPIC,
                lambda msg: self.goal(scene.goal_rover, msg, "preview"), 10))
            # Add a unique identity child so map exists in TF even when the EKF
            # only publishes Odometry. This does not assign a parent to map.
            self.tf = StaticTransformBroadcaster(self)
            origin = TransformStamped()
            origin.header.frame_id = FRAME
            origin.header.stamp = self.get_clock().now().to_msg()
            origin.child_frame_id = "field_rviz_origin_%d" % os.getpid()
            origin.transform.rotation.w = 1.0
            self.tf.sendTransform(origin)
            self.timer = self.create_timer(.1, self.draw)
            self.draw()

        def odometry(self, rover, msg):
            if not scene.receive_odometry(rover, msg, self.get_clock().now().nanoseconds, time.monotonic()):
                self.get_logger().warn(rover+": "+scene.errors[rover], throttle_duration_sec=2.)

        def goal(self, rover, msg, source):
            try:
                scene.receive_goal(rover, msg, source)
                self.get_logger().info("%s display goal: %.3f, %.3f (%s)" %
                                       (rover, *scene.goals[rover][:2], source))
            except ValueError as exc:
                self.get_logger().warn(str(exc), throttle_duration_sec=2.)

        def draw(self):
            self.publisher.publish(scene.markers(self.get_clock().now().to_msg(), time.monotonic()))

    return FieldVisualizer()


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--goal", nargs=3, action="append", default=[], metavar=("ROVER", "X", "Y"),
                        help="initial display goal, repeat for different rovers; coordinates in map/meters")
    parser.add_argument("--goal-rover", choices=ROVERS, default="roverpi1",
                        help="rover whose /goal_pose topic the RViz 2D Goal Pose tool publishes")
    parser.add_argument("--stale-after", type=float, default=.5, help="seconds before a rover is gray/stale")
    parser.add_argument("--no-rviz", action="store_true", help="publish markers without opening another window")
    args, ros_args = parser.parse_known_args(argv)
    if not math.isfinite(args.stale_after) or args.stale_after <= 0.:
        parser.error("--stale-after must be finite and positive")
    scene = FieldScene(args.stale_after, args.goal_rover)
    try:
        for rover, x, y in args.goal:
            scene.set_goal(rover, float(x), float(y))
    except ValueError as exc:
        parser.error(str(exc))
    return args, ros_args, scene


def main():
    args, ros_args, scene = parse_args()
    os.environ.setdefault("ROS_DOMAIN_ID", "4")
    os.environ.setdefault("ROS_LOCALHOST_ONLY", "0")
    os.environ.setdefault("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp")
    profile = Path(__file__).resolve().with_name("fastdds_mesh.xml")
    if profile.exists():
        os.environ.setdefault("FASTRTPS_DEFAULT_PROFILES_FILE", str(profile))
    os.environ.setdefault("QT_X11_NO_MITSHM", "1")
    if not Path("/dev/dri").exists() and not Path("/dev/nvidia0").exists():
        os.environ.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")
    if not args.no_rviz and (not os.environ.get("DISPLAY") or not shutil.which("rviz2")):
        raise SystemExit("Source ROS and configure DISPLAY/X11, or use --no-rviz")
    import rclpy
    rclpy.init(args=ros_args)
    node = create_node(scene)
    running = True
    process = None

    def stop(_signal, _frame):
        nonlocal running
        running = False

    handlers = {sig: signal.signal(sig, stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        with tempfile.TemporaryDirectory(prefix="rover-field-rviz-") as directory:
            config = Path(directory) / "field.rviz"
            config.write_text(rviz_config(scene.goal_rover))
            if not args.no_rviz:
                process = subprocess.Popen(["rviz2", "-d", str(config)], start_new_session=True)
            print("Measured field: %.2f m^2; markers: %s" % (field_geometry()[0], MARKER_TOPIC), flush=True)
            print("2D Goal Pose publishes /%s/goal_pose; an active position controller will move that rover."
                  % scene.goal_rover, flush=True)
            while running and rclpy.ok():
                if process is not None and process.poll() is not None:
                    if process.returncode:
                        raise RuntimeError("RViz exited with code %d; check X11/OpenGL output above" % process.returncode)
                    break
                rclpy.spin_once(node, timeout_sec=.1)
    finally:
        if process is not None and process.poll() is None:
            process.terminate()
            try:
                process.wait(timeout=3)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for sig, handler in handlers.items():
            signal.signal(sig, handler)


if __name__ == "__main__":
    main()
