#!/usr/bin/env python3
"""Arbitrate manual/auto commands and run cascaded AUV attitude and speed control."""

import csv
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Bool, Float64, Float64MultiArray
from std_srvs.srv import SetBool

from model1_control.control_math import PID, attitude, clamp, mix, wrap


class Controller(Node):
    def __init__(self):
        super().__init__("model1_controller")
        self.pid = {name: PID(self.declare_parameter(name, default).value) for name, default in {
            "heading": [0.75, 0.025, 0.25], "depth": [0.26, 0.002, 0.18],
            "pitch": [1.2, 0.055, 0.28], "roll": [0.4, 0.015, 0.15], "speed": [11.0, 3.0, 0.0],
        }.items()}
        for key, default in {"max_thrust": 28.0, "max_speed": 1.5, "max_pitch": 0.35,
                             "manual_thrust": 21.0, "manual_fin": 0.3, "timeout": 0.8}.items():
            setattr(self, key, self.declare_parameter(key, default).value)
        self.limit = math.radians(25)
        self.auto = False
        self.samples = {}
        self.mode = self.create_publisher(Bool, "/model1/auto_enabled", 10)
        names = ("upper_rudder_joint", "lower_rudder_joint", "port_elevator_joint", "starboard_elevator_joint")
        if self.declare_parameter("ros2_control", False).value:
            self.fin_commands = self.create_publisher(Float64MultiArray, "/fin_position_controller/commands", 10)
            self.fins = []
        else:
            self.fin_commands = None
            self.fins = [self.create_publisher(Float64, f"/model1/actuators/{name}", 10) for name in names]
        self.thrust = self.create_publisher(Float64, "/model/model1/joint/propeller_joint/cmd_thrust", 10)
        for key, cls, topic in (("odom", Odometry, "/model1/odom"), ("imu", Imu, "/model1/imu"),
                                ("depth", Float64, "/model1/depth"), ("manual", Twist, "/model1/manual"),
                                ("goal", Twist, "/model1/setpoint")):
            self.create_subscription(cls, topic, lambda msg, name=key: self.store(name, msg),
                                     qos_profile_sensor_data)
        self.create_service(SetBool, "/model1/set_auto", self.set_mode)
        self.last = None
        self.previous_speed = None
        self.file = None
        path = self.declare_parameter("csv_path", "").value
        if path:
            self.file = open(path, "w", encoding="utf-8", newline="", buffering=1)
            self.csv = csv.writer(self.file)
            self.csv.writerow(["t", "x", "y", "z", "heading_ref", "heading", "depth_ref", "depth",
                               "pitch_ref", "pitch", "roll_ref", "roll", "speed_ref", "speed", "thrust"])
        self.create_timer(0.05, self.update)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def store(self, key, msg):
        self.samples[key] = (self.now(), msg)

    def fresh(self, name, now):
        time, msg = self.samples.get(name, (-1e12, None))
        return msg if 0 <= now - time <= self.timeout else None

    def reset(self):
        for loop in self.pid.values():
            loop.reset()
        self.previous_speed = None

    def set_mode(self, request, response):
        if request.data != self.auto:
            self.auto = request.data
            self.samples.pop("manual", None)
            self.samples.pop("goal", None)
            self.reset()
            self.send(0, 0, 0, 0)
        response.success = True
        response.message = "autonomous" if self.auto else "manual"
        return response

    def send(self, force, yaw, pitch, roll):
        positions = mix(yaw, pitch, roll, self.limit)
        if self.fin_commands is not None:
            self.fin_commands.publish(Float64MultiArray(data=list(positions)))
        for publisher, position in zip(self.fins, positions):
            publisher.publish(Float64(data=float(position)))
        self.thrust.publish(Float64(data=float(force)))

    def update(self):
        now = self.now()
        dt = 0.05 if self.last is None else now - self.last
        self.last = now
        self.mode.publish(Bool(data=self.auto))
        if dt <= 0 or dt > 0.30:
            self.reset()
            self.send(0, 0, 0, 0)
            return
        if not self.auto:
            cmd = self.fresh("manual", now)
            if cmd and all(math.isfinite(v) for v in (cmd.linear.x, cmd.angular.z, cmd.angular.y)):
                self.send(min(self.max_thrust, self.manual_thrust * clamp(cmd.linear.x, 0, 1)),
                          self.manual_fin * clamp(cmd.angular.z, -1, 1),
                          self.manual_fin * clamp(cmd.angular.y, -1, 1), 0)
            else:
                self.send(0, 0, 0, 0)
            return

        goal, odom, depth = [self.fresh(name, now) for name in ("goal", "odom", "depth")]
        imu = self.fresh("imu", now)
        if any(sample is None for sample in (goal, odom, depth)):
            self.reset()
            self.send(0, 0, 0, 0)
            return
        if not all(math.isfinite(v) for v in (goal.linear.x, goal.linear.z, goal.angular.y, goal.angular.z)):
            self.reset()
            self.send(0, 0, 0, 0)
            return
        yaw, nose_up, roll = attitude(odom.pose.pose.orientation)
        twist = odom.twist.twist
        rates = imu.angular_velocity if imu else twist.angular
        speed = twist.linear.x
        p = odom.pose.pose.position
        target_speed = clamp(goal.linear.x, 0.0, self.max_speed)
        target_depth = max(0.2, goal.linear.z)
        reference_pitch = clamp(goal.angular.y, -self.max_pitch, self.max_pitch)
        if target_speed <= 0.02:
            self.reset()
            force = 0.0
            self.send(0, 0, 0, 0)
        else:
            # Positive depth is down, while positive commanded pitch raises the nose.
            vertical_velocity = (math.sin(nose_up) * twist.linear.x +
                                 math.cos(nose_up) * (math.sin(roll) * twist.linear.y +
                                                     math.cos(roll) * twist.linear.z))
            reference_pitch = self.pid["depth"].step(
                depth.data - target_depth, vertical_velocity, dt,
                -self.max_pitch, self.max_pitch, reference_pitch)
            authority = self.limit * clamp((abs(speed) - 0.12) / 0.35, 0.0, 1.0)
            rudder = self.pid["heading"].step(wrap(goal.angular.z - yaw), rates.z, dt, -authority, authority)
            elevator = self.pid["pitch"].step(reference_pitch - nose_up, -rates.y, dt,
                                               -0.75 * authority, 0.75 * authority)
            differential = self.pid["roll"].step(-roll, rates.x, dt, -0.25 * authority, 0.25 * authority)
            acceleration = 0.0 if self.previous_speed is None else (speed - self.previous_speed) / dt
            self.previous_speed = speed
            force = self.pid["speed"].step(target_speed - speed, acceleration, dt, 0.0, self.max_thrust,
                                           2.0 * target_speed + 8.0 * target_speed**2)
            self.send(force, rudder, elevator, differential)
        if self.file:
            self.csv.writerow([now, p.x, p.y, p.z, goal.angular.z, yaw, target_depth, depth.data,
                               reference_pitch, nose_up, 0.0, roll, target_speed, speed, force])


def main():
    rclpy.init()
    node = Controller()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node.file:
            node.file.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
