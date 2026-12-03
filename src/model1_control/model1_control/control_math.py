"""PID and mixer used by the simulation controller."""

import math


def clamp(value, lower, upper):
    return float(min(upper, max(lower, value)))


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def attitude(q):
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
    nose_up = -math.asin(clamp(2 * (q.w * q.y - q.z * q.x), -1, 1))
    roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x**2 + q.y**2))
    return yaw, nose_up, roll


class PID:
    def __init__(self, gains):
        self.kp, self.ki, self.kd = gains
        self.reset()

    def reset(self):
        self.integral = 0.0

    def step(self, error, rate, dt, lower, upper, feedforward=0.0):
        """Use measured rate for derivative and freeze integration into saturation."""
        base = feedforward + self.kp * error - self.kd * rate
        increment = self.ki * error * dt
        candidate = base + self.integral + increment
        if (lower <= candidate <= upper or
                candidate > upper and increment < 0 or candidate < lower and increment > 0):
            self.integral += increment
        return clamp(base + self.integral, lower, upper)


def mix(yaw, pitch, roll, fin_limit):
    yaw = clamp(yaw, -fin_limit, fin_limit)
    port = pitch - roll
    starboard = -pitch - roll
    scale = fin_limit / max(fin_limit, abs(port), abs(starboard))
    return (-yaw, yaw, port * scale, starboard * scale)
