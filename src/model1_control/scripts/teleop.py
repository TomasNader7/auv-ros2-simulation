#!/usr/bin/env python3
"""Keyboard drive for the simulated AUV. Run this in a separate terminal."""

import select
import sys
import termios
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_srvs.srv import SetBool

from model1_control.control_math import clamp


def main():
    if not sys.stdin.isatty():
        raise SystemExit("Run teleop in an interactive terminal.")
    rclpy.init()
    node = Node("model1_teleop")
    publisher = node.create_publisher(Twist, "/model1/manual", 10)
    mode = node.create_client(SetBool, "/model1/set_auto")
    original = termios.tcgetattr(sys.stdin)
    cmd = Twist()
    pending_mode = None
    print("W/S throttle up/down  A/D left/right  R/F ascend/descend  N neutral fins")
    print("Space stop and neutral  M manual  G autonomous  Q quit")
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            ready, _, _ = select.select([sys.stdin], [], [], 0.10)
            if ready:
                key = sys.stdin.read(1).lower()
                if key in ("q", ""):
                    break
                if key in ("w", "s"):
                    cmd.linear.x = clamp(cmd.linear.x + (0.1 if key == "w" else -0.1), 0, 1)
                if key in ("a", "d"):
                    cmd.angular.z = clamp(cmd.angular.z + (0.2 if key == "a" else -0.2), -1, 1)
                if key in ("r", "f"):
                    cmd.angular.y = clamp(cmd.angular.y + (0.2 if key == "r" else -0.2), -1, 1)
                if key == "n":
                    cmd.angular.y = cmd.angular.z = 0.0
                if key in (" ", "m", "g"):
                    cmd = Twist()
                    # Space also disarms autonomous propulsion.
                    if mode.service_is_ready():
                        pending_mode = mode.call_async(SetBool.Request(data=key == "g"))
                    else:
                        print("\nMode service is unavailable.")
                print(f"\rThrottle {cmd.linear.x:.1f}  Yaw {cmd.angular.z:+.1f}  Pitch {cmd.angular.y:+.1f}", end="", flush=True)
            publisher.publish(cmd)
            rclpy.spin_once(node, timeout_sec=0)
            if pending_mode and pending_mode.done():
                print(f"\nMode: {pending_mode.result().message}")
                pending_mode = None
    except KeyboardInterrupt:
        pass
    finally:
        publisher.publish(Twist())
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, original)
        print()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
