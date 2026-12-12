"""Verify preview decisions using simulated command, clock and observer inputs."""
from types import SimpleNamespace
from unittest.mock import Mock, patch

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import Twist
from laya_control.floor_velocity_preview import FloorVelocityPreview as Preview


def test_velocity_preview():
    n = SimpleNamespace(command=Twist(), command_until=0., clear_until=0.,
                        last_clear_stamp=None, pub=Mock())
    cmd = Twist()
    cmd.linear.x, cmd.angular.z = .14, .3
    status = DiagnosticStatus(level=DiagnosticStatus.OK, name='floor_observer/forward_path',
                              message='clear', values=[KeyValue(key='stop_preview', value='pass'),
                                                       KeyValue(key='speed_scale', value='1')])
    msg = DiagnosticArray(status=[status])
    msg.header.stamp.sec = 1

    def check(expected):
        Preview.publish_preview(n)
        assert n.pub.publish.call_args.args == (expected,)

    with patch('laya_control.floor_velocity_preview.monotonic', return_value=2.) as clock:
        Preview.on_command(n, cmd)
        check(Twist())
        Preview.on_status(n, msg)
        check(cmd)
        clock.return_value = 2.6
        check(Twist())
        clock.return_value = 3.1
        Preview.on_command(n, cmd)
        Preview.on_status(n, msg)
        check(Twist())
        msg.header.stamp.sec += 1
        Preview.on_status(n, msg)
        check(cmd)
        status.values[0].value = 'slow'
        status.values[1].value = '0.5'
        msg.header.stamp.sec += 1
        Preview.on_status(n, msg)
        half = Twist()
        half.linear.x, half.angular.z = .07, .15
        check(half)
        status.values[0].value = 'hold'
        Preview.on_status(n, msg)
        check(Twist())
        for speed in [0., -.1]:
            cmd.linear.x = speed
            Preview.on_command(n, cmd)
            check(cmd)
        cmd.linear.x = float('nan')
        Preview.on_command(n, cmd)
        check(Twist())
