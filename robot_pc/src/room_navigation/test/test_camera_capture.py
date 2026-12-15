"""Check the service capture path without a camera or live ROS network."""
from unittest.mock import Mock, patch

import pytest
from rclpy.time import Time
from robot_camera_interfaces.srv import CaptureImage
from room_navigation.snapshot import RoomCamera
from sensor_msgs.msg import CompressedImage


def test_camera_retries_before_settle_and_returns_original_jpeg():
    camera = object.__new__(RoomCamera)
    camera.node = Mock()
    camera.client = Mock()
    camera.node.get_clock.return_value.now.return_value = Time(seconds=11)
    frames = []
    for seconds in (10.1, 10.6):
        frame = CompressedImage(format='jpeg', data=b'\xff\xd8\xff\xd9')
        frame.header.stamp = Time(seconds=seconds).to_msg()
        frames.append(frame)
    camera.client.call_async.return_value.result.side_effect = [
        CaptureImage.Response(image=frame) for frame in frames]
    with patch('room_navigation.snapshot.rclpy.spin_until_future_complete'), \
            patch('room_navigation.snapshot.time.monotonic', return_value=0):
        result = camera._request_image(Time(seconds=10.3).nanoseconds, 8)
    assert result is frames[1]
    assert camera.client.call_async.call_count == 2


def test_failed_capture_does_not_use_cached_image():
    camera = object.__new__(RoomCamera)
    camera.node = Mock()
    camera.client = Mock()
    camera.client.call_async.return_value.result.return_value = CaptureImage.Response(error='stall')
    with patch('room_navigation.snapshot.rclpy.spin_until_future_complete'), \
            patch('room_navigation.snapshot.time.monotonic', return_value=0), \
            pytest.raises(ValueError, match='stall'):
        camera._request_image(0, 8)
