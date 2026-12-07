#!/usr/bin/env python3

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from geometry_msgs.msg import Pose2D
from std_msgs.msg import Float32
from std_msgs.msg import String

import tf2_ros
import serial
import re
import math

class RobotDriverNode(Node):
    def __init__(self):
        super().__init__('robot_driver_node')

        # 1. Подписка на /cmd_vel для приёма скоростей
        self.cmd_vel_sub = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        self.set_pose_sub = self.create_subscription(
            Pose2D,
            '/set_pose',
            self.set_pose_callback,
            10
        )

        self.command_sub = self.create_subscription(
            String,
            '/control_commands',
            self.command_callback,
            10
        )

        # 2. Паблишер одометрии
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.speed_pub = self.create_publisher(Float32, 'speed', 10)

        # 3. TF Broadcaster
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # 4. Открываем Serial-порт
        serial_port_path = self.declare_parameter('serial_port', '/dev/esp32').value
        self.wheel_separation = self.declare_parameter('wheel_separation_m', 0.187).value
        if not math.isfinite(self.wheel_separation) or self.wheel_separation <= 0:
            raise ValueError('wheel_separation_m must be positive and finite')
        self.ser = serial.Serial(serial_port_path, baudrate=115200, timeout=0.01)
        self.get_logger().info(f"Opened serial port: {serial_port_path}")

        # 5. Регулярка для парсинга строк вида: "POS X=120.00 Y=150.00 Th=0.45"
        self.pos_pattern = re.compile(r'POS X=([\-\d\.]+) Y=([\-\d\.]+) Th=([\-\d\.]+)')

        self.speed_pattern = re.compile(r'SPD L=([\-\d\.]+) mm/s R=([\-\d\.]+) mm/s')

        # 6. Периодический таймер для чтения данных из Serial
        self.timer_period = 0.02  # 50 Гц
        self.read_serial_timer = self.create_timer(self.timer_period, self.read_serial_timer_callback)

    def cmd_vel_callback(self, msg: Twist):
        """
        Колбэк, вызывается при приходе сообщения в /cmd_vel
        Отправляем команду скорости на ESP32 по Serial.
        """
        self.get_logger().info(
        f"Received cmd_vel: linear={msg.linear.x:.3f}, "
        f"angular={msg.angular.z:.3f}"
        )
        linear_velocity = msg.linear.x * 1000.0  # м/с -> мм/с
        angular_velocity = msg.angular.z         # рад/с

        command = f"SET_VELOCITY {linear_velocity:.2f} {angular_velocity:.2f}\n"
        try:
            self.ser.write(command.encode())
            self.get_logger().info(f"Sent command: {command.strip()}")
        except serial.SerialException as e:
            self.get_logger().error(f"Failed to write to serial: {e}")
    
    def set_pose_callback(self, msg: Pose2D):
        x = msg.x * 1000
        y = msg.y * 1000
        command = f"SET_POSE {x:.2f} {y:.2f} {msg.theta:.2f}\n"
        try:
            self.ser.write(command.encode())
            self.get_logger().info(f"Sent command: {command.strip()}")
        except serial.SerialException as e:
            self.get_logger().error(f"Failed to write to serial: {e}")

    def command_callback(self, msg: String):
        command = msg.data
        try:
            self.ser.write(command.encode())
            self.get_logger().info(f"Sent command: {command.strip()}")
        except serial.SerialException as e:
            self.get_logger().error(f"Failed to write to serial: {e}")

    def read_serial_timer_callback(self):
        try:
            while self.ser.in_waiting > 0:
                line = self.ser.readline().decode('ascii', errors='ignore').strip()
                if not line:
                    continue

                speed_match = self.speed_pattern.search(line)
                if speed_match:
                    left_mm_s, right_mm_s = map(float, speed_match.groups())

                match = self.pos_pattern.search(line)
                if match:
                    x = float(match.group(1)) / 1000.0
                    y = float(match.group(2)) / 1000.0
                    th = float(match.group(3))

                    now = self.get_clock().now().to_msg()

                    odom_msg = Odometry()
                    odom_msg.header.stamp = now
                    odom_msg.header.frame_id = 'odom'
                    odom_msg.child_frame_id = 'base_link'
                    odom_msg.pose.pose.position.x = x
                    odom_msg.pose.pose.position.y = y
                    odom_msg.pose.pose.orientation.w = math.cos(th / 2)
                    odom_msg.pose.pose.orientation.z = math.sin(th / 2)
                    if speed_match:
                        odom_msg.twist.twist.linear.x = (left_mm_s + right_mm_s) / 2000.0
                        odom_msg.twist.twist.angular.z = (right_mm_s - left_mm_s) / (1000.0 * self.wheel_separation)
                    self.odom_pub.publish(odom_msg)

                    t = TransformStamped()
                    t.header.stamp = now
                    t.header.frame_id = 'odom'
                    t.child_frame_id = 'base_link'
                    t.transform.translation.x = x
                    t.transform.translation.y = y
                    t.transform.rotation = odom_msg.pose.pose.orientation
                    self.tf_broadcaster.sendTransform(t)

                if speed_match:
                    ros_msg = Float32()
                    ros_msg.data = left_mm_s + right_mm_s
                    self.speed_pub.publish(ros_msg)

        except serial.SerialException as e:
            self.get_logger().error(f"Failed to read from serial: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = RobotDriverNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
