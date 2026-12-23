#!/usr/bin/env python3
"""Bridge ROS commands and ESP32 odometry over a full-duplex serial port."""
import math
import re
import time

from geometry_msgs.msg import Pose2D, TransformStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
import serial
from std_msgs.msg import Float32, String
import tf2_ros


class RobotDriverNode(Node):
    """Serialize all writes while allowing telemetry to run independently."""

    def __init__(self):
        super().__init__('robot_driver_node')
        port = self.declare_parameter('serial_port', '/dev/esp32').value
        self.wheel_separation = self.declare_parameter('wheel_separation_m', 0.187).value
        if not math.isfinite(self.wheel_separation) or self.wheel_separation <= 0:
            raise ValueError('wheel_separation_m must be positive and finite')
        self.ser = serial.Serial(port, baudrate=115200, timeout=0.01, write_timeout=0.05)
        self._resync_write = False
        self.get_logger().info(f'Opened serial port: {port}')

        # All three writers share the default mutually exclusive callback group.
        # Keep only the latest velocity if writing to the port takes too long.
        self.create_subscription(Twist, '/cmd_vel', self.cmd_vel_callback, 1)
        self.create_subscription(Pose2D, '/set_pose', self.set_pose_callback, 10)
        self.create_subscription(String, '/control_commands', self.command_callback, 10)

        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.speed_pub = self.create_publisher(Float32, 'speed', 10)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        self.pos_pattern = re.compile(r'POS X=([\-\d.]+) Y=([\-\d.]+) Th=([\-\d.]+)')
        self.speed_pattern = re.compile(r'SPD L=([\-\d.]+) mm/s R=([\-\d.]+) mm/s')
        self._partial = b''
        self._reader = MutuallyExclusiveCallbackGroup()
        self.create_timer(0.02, self.read_serial_timer_callback, callback_group=self._reader)

    def _write(self, command):
        data = (command.rstrip('\r\n') + '\n').encode()
        if self._resync_write:
            # Separate the next command (especially zero velocity) from any truncated line.
            data = b'\n' + data
        started = time.monotonic()
        try:
            if self.ser.write(data) != len(data):
                raise serial.SerialTimeoutException('partial write')
            self._resync_write = False
        except (serial.SerialException, OSError) as exc:
            # Never replay a possibly stale movement command after a timeout.
            self._resync_write = True
            elapsed = (time.monotonic() - started) * 1000
            self.get_logger().error(
                f'UART write failed after {elapsed:.1f} ms: {exc}', throttle_duration_sec=1.0)

    def cmd_vel_callback(self, msg: Twist):
        """Convert m/s to mm/s and retain rad/s."""
        linear, angular = msg.linear.x * 1000.0, msg.angular.z
        if not math.isfinite(linear) or not math.isfinite(angular):
            self.get_logger().error('Invalid /cmd_vel', throttle_duration_sec=1.0)
            return
        self._write(f'SET_VELOCITY {linear:.2f} {angular:.2f}')

    def set_pose_callback(self, msg: Pose2D):
        """Set the ESP32 pose in mm and radians."""
        self._write(f'SET_POSE {msg.x * 1000:.2f} {msg.y * 1000:.2f} {msg.theta:.2f}')

    def command_callback(self, msg: String):
        """Terminate raw ESP32 commands even when the publisher omits LF."""
        self._write(msg.data)

    def read_serial_timer_callback(self):
        """Process a bounded batch, retaining incomplete lines across reads."""
        try:
            count = min(self.ser.in_waiting, 4096)
            if not count:
                return
            lines = (self._partial + self.ser.read(count)).split(b'\n')
        except (serial.SerialException, OSError) as exc:
            self.get_logger().error(f'UART read failed: {exc}', throttle_duration_sec=1.0)
            return
        self._partial = lines.pop()[-4096:]
        for raw in lines:
            try:
                self._publish_line(raw.decode('ascii'))
            except ValueError:
                self.get_logger().warning('Invalid UART telemetry', throttle_duration_sec=1.0)

    def _publish_line(self, line):
        speed = self.speed_pattern.search(line)
        if speed:
            left, right = map(float, speed.groups())

        pose = self.pos_pattern.search(line)
        if pose:
            x, y, theta = map(float, pose.groups())
            odom = Odometry()
            odom.header.stamp = self.get_clock().now().to_msg()
            odom.header.frame_id = 'odom'
            odom.child_frame_id = 'base_link'
            odom.pose.pose.position.x = x / 1000.0
            odom.pose.pose.position.y = y / 1000.0
            odom.pose.pose.orientation.w = math.cos(theta / 2)
            odom.pose.pose.orientation.z = math.sin(theta / 2)
            if speed:
                odom.twist.twist.linear.x = (left + right) / 2000.0
                odom.twist.twist.angular.z = (right - left) / (1000.0 * self.wheel_separation)
            self.odom_pub.publish(odom)

            transform = TransformStamped()
            transform.header = odom.header
            transform.child_frame_id = odom.child_frame_id
            transform.transform.translation.x = odom.pose.pose.position.x
            transform.transform.translation.y = odom.pose.pose.position.y
            transform.transform.rotation = odom.pose.pose.orientation
            self.tf_broadcaster.sendTransform(transform)

        if speed:
            self.speed_pub.publish(Float32(data=left + right))


def main(args=None):
    """Run one reader and one serialized group of writers."""
    rclpy.init(args=args)
    node = RobotDriverNode()
    executor = MultiThreadedExecutor(num_threads=2)
    try:
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.ser.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
