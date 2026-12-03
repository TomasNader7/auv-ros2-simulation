#!/usr/bin/env python3
"""Follow a 3D waypoint mission with cross-track guidance and local range-based avoidance."""

from collections import deque
import math

import rclpy
from geometry_msgs.msg import PoseArray, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, ColorRGBA, String
from visualization_msgs.msg import Marker
import yaml

from model1_control.control_math import attitude, clamp


class Navigator(Node):
    def __init__(self):
        super().__init__("model1_navigator")
        self.speed = self.declare_parameter("cruise_speed", 1.0).value
        self.radius = self.declare_parameter("acceptance_radius", 0.9).value
        self.lookahead = self.declare_parameter("lookahead", 2.5).value
        self.stop_distance = self.declare_parameter("stop_distance", 1.2).value
        self.avoid_distance = self.declare_parameter("avoid_distance", 4.0).value
        self.surface_z = self.declare_parameter("surface_z", 0.0).value
        self.odom = self.scan = self.anchor = self.detour = None
        self.auto = False
        self.path = deque(maxlen=3000)
        self.status = None
        self.index = 0
        self.points = []
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.plan = self.create_publisher(Path, "/model1/planned_path", latched)
        self.trace = self.create_publisher(Path, "/model1/actual_path", 5)
        self.markers = self.create_publisher(Marker, "/model1/waypoints", latched)
        self.state = self.create_publisher(String, "/model1/mission_status", latched)
        self.command = self.create_publisher(Twist, "/model1/setpoint", 10)
        self.create_subscription(Odometry, "/model1/odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/model1/sonar", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Bool, "/model1/auto_enabled", self.on_mode, 10)
        self.create_subscription(PoseArray, "/model1/mission", self.on_mission, 10)
        path = self.declare_parameter("mission_file", "").value
        if path:
            with open(path, encoding="utf-8") as stream:
                self.load(yaml.safe_load(stream)["waypoints"])
        self.create_timer(0.10, self.update)
        self.create_timer(0.25, self.record_path)

    def stamp(self):
        return self.get_clock().now()

    def on_odom(self, message):
        self.odom = (self.stamp(), message)

    def on_scan(self, message):
        self.scan = (self.stamp(), message)

    def on_mode(self, message):
        self.auto = message.data

    def on_mission(self, message):
        if message.header.frame_id != "world":
            self.get_logger().warning("Mission waypoint frame must be world.")
            return
        self.load([(p.position.x, p.position.y, p.position.z) for p in message.poses])

    def load(self, points):
        if any(len(p) != 3 or not all(math.isfinite(v) for v in p) or
               not -9.0 < p[2] <= self.surface_z - 0.35 for p in points):
            self.get_logger().warning("Mission rejected. Use finite world coordinates between seabed and surface.")
            return
        self.points = points
        self.index = 0
        self.detour = self.anchor = None
        self.status = None
        self.publish_plan()

    def publish_plan(self):
        plan = Path()
        plan.header.frame_id = "world"
        plan.header.stamp = self.stamp().to_msg()
        marker = Marker()
        marker.header = plan.header
        marker.ns = "mission"
        marker.type = Marker.SPHERE_LIST
        marker.action = Marker.ADD if self.points else Marker.DELETE
        marker.pose.orientation.w = 1.0
        marker.scale.x = marker.scale.y = marker.scale.z = 0.22
        marker.color = ColorRGBA(r=1.0, g=0.75, b=0.1, a=1.0)
        waypoints = [self.anchor, *self.points] if self.anchor is not None else self.points
        for index, (x, y, z) in enumerate(waypoints):
            pose = PoseStamped(header=plan.header)
            pose.pose.orientation.w = 1.0
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = x, y, z
            plan.poses.append(pose)
            if self.anchor is None or index > 0:
                marker.points.append(pose.pose.position)
        self.plan.publish(plan)
        self.markers.publish(marker)

    def record_path(self):
        if self.odom is None:
            return
        state = self.odom[1]
        self.path.append(PoseStamped(header=state.header, pose=state.pose.pose))
        self.trace.publish(Path(header=state.header, poses=list(self.path)))

    def report(self, value):
        if self.status != value:
            self.status = value
            self.state.publish(String(data=value))

    def observation(self, sample):
        if sample is not None and 0 <= (self.stamp() - sample[0]).nanoseconds / 1e9 <= 0.8:
            return sample[1]
        return None

    def obstacle_ranges(self, scan):
        front, left, right = [], [], []
        for index, measured in enumerate(scan.ranges):
            if math.isnan(measured) or measured < scan.range_min:
                continue
            angle = scan.angle_min + index * scan.angle_increment
            distance = min(measured, scan.range_max)
            if abs(angle) <= 0.22:
                front.append(distance)
            if angle >= 0.18:
                left.append(distance)
            if angle <= -0.18:
                right.append(distance)
        if not front or not left or not right:
            return None
        return min(front), sum(left) / len(left), sum(right) / len(right)

    def update(self):
        if not self.auto:
            self.report("manual")
            return
        if not self.points or self.index == len(self.points):
            self.command.publish(Twist())
            self.report("complete" if self.points else "no_mission")
            return
        odom = self.observation(self.odom)
        scan = self.observation(self.scan)
        ranges = self.obstacle_ranges(scan) if scan else None
        if odom is None or ranges is None:
            self.report("waiting_for_feedback")
            self.command.publish(Twist())
            return
        pose = odom.pose.pose
        pos = (pose.position.x, pose.position.y, pose.position.z)
        yaw, _, _ = attitude(pose.orientation)
        if self.anchor is None:
            self.anchor = pos
            self.publish_plan()
        waypoint = self.points[self.index]
        if math.dist(pos, waypoint) <= self.radius:
            self.index += 1
            self.detour = None
            self.anchor = waypoint
            self.report(f"reached_{self.index}")
            if self.index == len(self.points):
                self.command.publish(Twist())
                self.report("complete")
                return
            waypoint = self.points[self.index]

        # Look ahead along the active leg to correct lateral tracking error.
        leg = tuple(b - a for a, b in zip(self.anchor, waypoint))
        length = math.sqrt(sum(v * v for v in leg))
        along = sum((p - a) * v for p, a, v in zip(pos, self.anchor, leg)) / max(length, 0.001)
        fraction = clamp((along + self.lookahead) / max(length, 0.001), 0.0, 1.0)
        target = tuple(a + fraction * v for a, v in zip(self.anchor, leg))
        delta = tuple(a - b for a, b in zip(target, pos))
        cmd = Twist()
        cmd.linear.x = self.speed
        cmd.linear.z = self.surface_z - target[2]
        # Depth PID supplies the feedback term. The leg slope is feedforward.
        cmd.angular.y = math.atan2(leg[2], max(0.5, math.hypot(*leg[:2])))
        cmd.angular.z = math.atan2(delta[1], delta[0])
        front, left, right = ranges
        if front < self.avoid_distance and self.detour is None:
            steer = 1 if left >= right else -1
            heading = yaw + 0.85 * steer
            self.detour = (pos[0] + 3.7 * math.cos(heading), pos[1] + 3.7 * math.sin(heading))
        if self.detour is not None and math.dist(pos[:2], self.detour) < 0.8:
            self.detour = None
        if self.detour is not None:
            cmd.angular.z = math.atan2(self.detour[1] - pos[1], self.detour[0] - pos[0])
            cmd.angular.y = 0.0
            cmd.linear.z = self.surface_z - pos[2]
            cmd.linear.x = max(0.45, self.speed * 0.75)
        if front < self.stop_distance:
            self.command.publish(Twist())
            self.report("blocked")
            return
        self.report("avoiding" if self.detour else f"tracking_{self.index + 1}")
        self.command.publish(cmd)


def main():
    rclpy.init()
    node = Navigator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
