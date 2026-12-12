"""Show the effect of the floor observer on differential-drive commands."""
from math import isfinite
from time import monotonic

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import Twist
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.node import Node


class FloorVelocityPreview(Node):
    """Compare the final drive command with a forward-only stop preview."""

    def __init__(self):
        super().__init__('floor_velocity_preview')
        self.command = Twist()
        self.command_until = self.clear_until = 0.0
        self.last_clear_stamp = None
        self.pub = self.create_publisher(Twist, '/laya/cmd_vel_preview', 1)
        self.create_subscription(Twist, '/cmd_vel', self.on_command, 1)
        self.create_subscription(DiagnosticArray, '/laya/floor_status', self.on_status, 1)
        steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.05, self.publish_preview, clock=steady_clock)

    def on_command(self, cmd):
        self.command = cmd
        self.command_until = monotonic() + 0.5

    def on_status(self, msg):
        stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
        scale = 0.0
        for status in msg.status:
            if status.name != 'floor_observer/forward_path':
                continue
            fields = {v.key: v.value for v in status.values}
            valid = status.level in (DiagnosticStatus.OK, DiagnosticStatus.WARN)
            if (valid and status.message in ('clear', 'blocked')
                    and fields.get('stop_preview') in ('pass', 'slow')):
                try:
                    scale = float(fields['speed_scale'])
                except (KeyError, ValueError):
                    pass
            break
        if self.last_clear_stamp is not None and stamp < self.last_clear_stamp:
            self.clear_until = 0.0
            self.last_clear_stamp = stamp
            return
        if not 0 < scale <= 1 or stamp <= 0:
            self.clear_until = 0.0
        elif self.last_clear_stamp is None or stamp > self.last_clear_stamp:
            self.clear_until = monotonic() + 1.0
            self.last_clear_stamp = stamp
            self.speed_scale = scale

    def publish_preview(self):
        now = monotonic()
        cmd = self.command
        axes = (cmd.linear.x, cmd.linear.y, cmd.linear.z,
                cmd.angular.x, cmd.angular.y, cmd.angular.z)
        if (now >= self.command_until or not all(isfinite(x) for x in axes)
                or any((cmd.linear.y, cmd.linear.z, cmd.angular.x, cmd.angular.y))
                or (cmd.linear.x > 0 and now >= self.clear_until)):
            cmd = Twist()
        elif cmd.linear.x > 0 and self.speed_scale < 1:
            scaled = Twist()
            scaled.linear.x = cmd.linear.x * self.speed_scale
            scaled.angular.z = cmd.angular.z * self.speed_scale
            cmd = scaled
        self.pub.publish(cmd)


def main(args=None):
    """Run the passive velocity preview on the PC."""
    rclpy.init(args=args)
    node = FloorVelocityPreview()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
