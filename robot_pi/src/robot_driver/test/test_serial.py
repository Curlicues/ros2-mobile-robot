"""Exercise the actual driver callbacks without a ROS graph or a serial device."""
from threading import Event, Thread
from unittest.mock import Mock, patch

from geometry_msgs.msg import Pose2D, Twist
import pytest
from rclpy.time import Time
from robot_driver import robot_driver_node as driver
import serial
from std_msgs.msg import Float32, String


@pytest.fixture
def node():
    """Substitute only the ROS and serial endpoints."""
    with patch.object(driver.Node, '__init__', return_value=None), \
            patch.object(driver.serial, 'Serial') as port, \
            patch.object(driver.tf2_ros, 'TransformBroadcaster'):
        obj = driver.RobotDriverNode.__new__(driver.RobotDriverNode)
        obj.declare_parameter = Mock(side_effect=lambda key, value: Mock(value=value))
        obj.create_subscription = Mock()
        obj.create_timer = Mock()
        obj.create_publisher = Mock(side_effect=lambda *args: Mock())
        obj.get_logger = Mock()
        obj.get_clock = Mock()
        obj.get_clock().now.return_value = Time(seconds=10)
        obj.__init__()
        assert port.call_args.kwargs['write_timeout'] == .05
        assert obj.create_timer.call_args.kwargs['callback_group'] is obj._reader
        assert all('callback_group' not in call.kwargs
                   for call in obj.create_subscription.call_args_list)
        obj.ser.write.side_effect = len
        yield obj


def feed(node, data):
    """Provide one serial read, which may contain a partial line."""
    node.ser.in_waiting = len(data)
    node.ser.read.return_value = data
    node.read_serial_timer_callback()


def test_feedback_while_write_is_blocked(node):
    """A stalled writer must not lock out the independent reader."""
    writing, release = Event(), Event()

    def stall(data):
        writing.set()
        release.wait(2)
        raise serial.SerialTimeoutException('test')

    node.ser.write.side_effect = stall
    worker = Thread(target=node.cmd_vel_callback, args=(Twist(),))
    worker.start()
    try:
        assert writing.wait(1)
        feed(node, b'POS X=100.00 Y=-250.00 Th=0.40 ENC L=10 R=20 SP')
        node.odom_pub.publish.assert_not_called()
        feed(node, b'D L=0.00 mm/s R=187.00 mm/s\r\n')
        node.odom_pub.publish.assert_called_once()
        node.tf_broadcaster.sendTransform.assert_called_once()
        node.speed_pub.publish.assert_called_once_with(Float32(data=187.0))
        odom = node.odom_pub.publish.call_args.args[0]
        tf = node.tf_broadcaster.sendTransform.call_args.args[0]
        assert odom.header == tf.header
        assert odom.header.frame_id == 'odom' and tf.child_frame_id == 'base_link'
        assert odom.pose.pose.position.x == .1 and tf.transform.translation.y == -.25
        assert odom.twist.twist.angular.z == 1.
        assert odom.twist.twist.linear.x == .0935
        assert worker.is_alive()
    finally:
        release.set()
        worker.join(2)
    assert not worker.is_alive()
    node.ser.write.assert_called_once()
    node.get_logger().error.assert_called_once()
    feed(node, b'SPD L=-25.00 mm/s R=50.00 mm/s\n')
    assert node.speed_pub.publish.call_count == 2
    node.odom_pub.publish.assert_called_once()
    node.tf_broadcaster.sendTransform.assert_called_once()


def test_commands_and_validation(node):
    """Keep the original units and one LF per command, without velocity logging."""
    command = Twist()
    command.linear.x, command.angular.z = .125, -.4
    node.cmd_vel_callback(command)
    node.ser.write.assert_called_once_with(b'SET_VELOCITY 125.00 -0.40\n')
    node.set_pose_callback(Pose2D(x=.25, y=-.2, theta=.4))
    node.ser.write.assert_called_with(b'SET_POSE 250.00 -200.00 0.40\n')
    for raw in ('STOP', 'STOP\r\n'):
        node.command_callback(String(data=raw))
        node.ser.write.assert_called_with(b'STOP\n')
    assert node.get_logger().info.call_count == 1  # Port opened.
    command.angular.z = float('nan')
    node.cmd_vel_callback(command)
    assert node.ser.write.call_count == 4


def test_partial_write_is_not_replayed(node):
    """Report a short write once without retrying the original command."""
    node.ser.write.side_effect = lambda data: 2
    node.cmd_vel_callback(Twist())
    node.ser.write.assert_called_once()
    node.get_logger().error.assert_called_once()
    node.ser.write.side_effect = len
    node.cmd_vel_callback(Twist())
    node.ser.write.assert_called_with(b'\nSET_VELOCITY 0.00 0.00\n')
    node.cmd_vel_callback(Twist())
    node.ser.write.assert_called_with(b'SET_VELOCITY 0.00 0.00\n')
