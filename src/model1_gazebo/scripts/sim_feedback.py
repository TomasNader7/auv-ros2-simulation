#!/usr/bin/env python3
"""Publish the sim state with ROS frame IDs and hydrostatic pressure."""

import copy
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import FluidPressure, Image, Imu, LaserScan
from std_msgs.msg import Float64
from tf2_ros import TransformBroadcaster


class Feedback(Node):
    def __init__(self):
        super().__init__("model1_feedback")
        self.density = self.declare_parameter("density", 1025.0).value
        self.gravity = self.declare_parameter("gravity", 9.81).value
        self.surface = self.declare_parameter("surface_z", 0.0).value
        self.odom = self.create_publisher(Odometry, "/model1/odom", 10)
        self.depth = self.create_publisher(Float64, "/model1/depth", 10)
        self.pressure = self.create_publisher(FluidPressure, "/model1/pressure", 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Odometry, "/model1/ground_truth", self.state, qos_profile_sensor_data)
        for cls, name, output, frame in (
            (Imu, "imu", "imu", "imu_link"),
            (LaserScan, "sonar", "sonar", "sonar_link"),
            (Image, "camera", "camera/image", "camera_optical_frame"),
        ):
            publisher = self.create_publisher(cls, f"/model1/{output}", qos_profile_sensor_data)

            def relay(msg, pub=publisher, frame_id=frame):
                msg.header.frame_id = frame_id
                pub.publish(msg)

            self.create_subscription(cls, f"/model1/{name}/raw", relay, qos_profile_sensor_data)

    def state(self, truth):
        msg = copy.deepcopy(truth)
        msg.header.frame_id = "world"
        msg.child_frame_id = "base_link"
        self.odom.publish(msg)

        pose = msg.pose.pose
        transform = TransformStamped(header=msg.header, child_frame_id="base_link")
        transform.transform.translation.x = pose.position.x
        transform.transform.translation.y = pose.position.y
        transform.transform.translation.z = pose.position.z
        transform.transform.rotation = pose.orientation
        self.tf.sendTransform(transform)

        base_depth = max(0.0, self.surface - pose.position.z)
        self.depth.publish(Float64(data=base_depth))
        q = pose.orientation
        body_z_in_world_z = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
        sensor_depth = max(0.0, self.surface - pose.position.z + 0.09 * body_z_in_world_z)
        pressure = FluidPressure()
        pressure.header.stamp = msg.header.stamp
        pressure.header.frame_id = "pressure_link"
        pressure.fluid_pressure = 101325.0 + self.density * self.gravity * sensor_depth
        if math.isfinite(pressure.fluid_pressure):
            self.pressure.publish(pressure)


def main():
    rclpy.init()
    node = Feedback()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
