#!/usr/bin/env python3
"""Send fixed setpoint steps on simulation time for reproducible tuning runs."""

import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.parameter import Parameter
from std_srvs.srv import SetBool


class StepTrial(Node):
    def __init__(self):
        super().__init__("model1_step_trial",
                         parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.client = self.create_client(SetBool, "/model1/set_auto")
        self.command = self.create_publisher(Twist, "/model1/setpoint", 10)
        self.start = self.armed = None
        self.done = False
        self.create_timer(0.1, self.tick)

    def tick(self):
        if self.armed is None:
            if self.client.service_is_ready():
                self.armed = self.client.call_async(SetBool.Request(data=True))
            return
        if not self.armed.done():
            return
        if not self.armed.result().success:
            self.done = True
            return
        now = self.get_clock().now().nanoseconds / 1e9
        if self.start is None:
            self.start = now
        elapsed = now - self.start
        # Launch with obstacles:=false and navigation:=false. Reuse the same sequence for current comparisons.
        goal = Twist()
        goal.linear.x = 0.8 if elapsed < 10 else 1.05
        goal.angular.z = math.radians(-30 if elapsed < 22 else 30)
        goal.linear.z = 2.0 if elapsed < 38 else 3.0
        if elapsed >= 58:
            self.command.publish(Twist())
            self.done = True
        else:
            self.command.publish(goal)


def main():
    rclpy.init()
    node = StepTrial()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
