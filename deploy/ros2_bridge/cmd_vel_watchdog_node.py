"""Last Twist gate before the SCOUT driver. Importing this module needs no ROS."""

import math
import time


ZERO = (0.0, 0.0, 0.0)
TIMEOUT_S = 0.250
MAX_LINEAR = 0.15  # m/s, safe_bringup, including diagonal motion
MAX_YAW = 0.40     # rad/s


class WatchdogCore:
    """Single-threaded gate. Supply monotonic receipt times in seconds.

    For a direct stream use update() and output(). With a smoother, also call
    observe_source() on its raw input so repeated output cannot renew that lease.
    """

    def __init__(self, wheels="standard", *, require_source=False):
        if wheels not in ("standard", "mecanum"):
            raise ValueError("wheels must be standard or mecanum")
        self.wheels = wheels
        self.require_source = require_source
        self._source_at = None
        self._command_at = None
        self._command = ZERO

    @staticmethod
    def _fresh(stamp, now):
        return stamp is not None and 0.0 <= now - stamp < TIMEOUT_S

    def _valid(self, vx, vy, wz, now):
        return (all(math.isfinite(v) for v in (vx, vy, wz, now))
                and (self.wheels == "mecanum" or vy == 0.0))

    def stop(self):
        self._command_at = None
        self._command = ZERO
        return ZERO

    def observe_source(self, vx, vy, wz, *, now):
        """Return False on a rejected raw Twist. Never forward raw velocities."""
        if not self._valid(vx, vy, wz, now):
            self._source_at = None
            self.stop()
            return False
        if not self._fresh(self._source_at, now):
            self.stop()  # A resumed producer must not resurrect a cached command.
        self._source_at = now
        return True

    def update(self, vx, vy, wz, *, now):
        """Accept a final Twist and return the permitted (vx, vy, wz)."""
        if not self._valid(vx, vy, wz, now):
            return self.stop()
        speed = math.hypot(vx, vy)
        if speed > MAX_LINEAR:
            scale = MAX_LINEAR / speed
            vx, vy = vx * scale, vy * scale
        self._command = (vx, vy, max(-MAX_YAW, min(wz, MAX_YAW)))
        self._command_at = now
        return self.output(now)

    def output(self, now):
        if self.require_source and not self._fresh(self._source_at, now):
            return self.stop()
        if not self._fresh(self._command_at, now):
            return self.stop()
        return self._command


def main(args=None):
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node

    class WatchdogNode(Node):
        def __init__(self):
            super().__init__("cmd_vel_watchdog")
            wheels = self.declare_parameter("wheels", "standard").value
            self.core = WatchdogCore(wheels, require_source=True)
            self.pub = self.create_publisher(Twist, "scout/cmd_vel", 1)
            self.create_subscription(Twist, "cmd_vel_nav", self.on_source, 1)
            self.create_subscription(Twist, "cmd_vel", self.on_command, 1)
            # Independent deadlines. Neither ROS /clock nor the smoother can
            # postpone the raw timeout. No polling interval is added to 250 ms.
            clock = Clock(clock_type=ClockType.STEADY_TIME)
            self.source_timer = self.create_timer(TIMEOUT_S, self.expire, clock=clock)
            self.command_timer = self.create_timer(TIMEOUT_S, self.expire, clock=clock)
            self.publish(ZERO)

        def publish(self, velocity):
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.angular.z = velocity
            self.pub.publish(msg)

        def expire(self):
            self.publish(self.core.stop())

        def on_source(self, msg):
            self.source_timer.reset()
            if not self.core.observe_source(
                msg.linear.x, msg.linear.y, msg.angular.z, now=time.monotonic()
            ):
                self.publish(ZERO)

        def on_command(self, msg):
            self.command_timer.reset()
            self.publish(self.core.update(
                msg.linear.x, msg.linear.y, msg.angular.z, now=time.monotonic()
            ))

    rclpy.init(args=args)
    node = WatchdogNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.expire()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
