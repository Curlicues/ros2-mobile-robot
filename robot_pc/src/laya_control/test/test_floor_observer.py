"""Check the overlay decision for synthetic floor scenes."""
from laya_control.floor_observer import locate
import numpy as np


def test_floor_and_object_contact():
    image = np.full((240, 320, 3), 165, np.uint8)
    assert not locate(image)[1]
    image[110:175, 130:190] = 30
    _, contacts = locate(image)
    assert len(contacts) == 1 and contacts[0][0]
    assert 170 <= contacts[0][1][1] <= 177
    image[:] = 165
    image[110:132, :45] = 30
    _, contacts = locate(image)
    assert len(contacts) == 1 and not contacts[0][0]
    image[:] = 165
    image[150:185, :45] = 30
    _, contacts = locate(image)
    assert len(contacts) == 1 and contacts[0][0]


def test_right_box_shadow_crosses_corridor():
    image = np.full((240, 320, 3), 165, np.uint8)
    image[90:144, 285:] = 20
    image[144:174, 285:] = 100
    _, contacts = locate(image)
    assert len(contacts) == 1
    hit, point, _ = contacts[0]
    assert not hit and abs(point[1] - 144) <= 2
    image[144:174, 285:] = 20
    _, contacts = locate(image)
    assert len(contacts) == 1 and contacts[0][0]


def test_gray_obstacle_without_shadow_edge_is_kept():
    image = np.full((240, 320, 3), 165, np.uint8)
    image[135:180, 130:190] = 100
    _, contacts = locate(image)
    assert len(contacts) == 1 and contacts[0][0]


def test_smooth_floor_reflection_has_no_contact():
    y, x = np.indices((240, 320))
    light = 135 + 75*np.exp(-((x-170)/36)**2 - ((y-121)/24)**2)
    image = np.repeat(light.astype(np.uint8)[:, :, None], 3, axis=2)
    assert not locate(image)[1]


def test_floor_seam_in_cast_shadow_does_not_create_second_object():
    image = np.full((240, 320, 3), 165, np.uint8)
    image[90:144, 285:] = 20
    image[144:174, 285:] = 100
    image[153:156, 285:] = 210
    _, contacts = locate(image)
    assert len(contacts) == 1 and not contacts[0][0]


def test_status_sequence_on_camera_loss_and_recovery():
    from types import SimpleNamespace
    from unittest.mock import Mock

    import cv2
    from diagnostic_msgs.msg import DiagnosticStatus
    from laya_control.floor_observer import FloorObserver
    from rclpy.time import Time
    from sensor_msgs.msg import CompressedImage

    node = SimpleNamespace(last_header=None, max_age_ns=10**9, pub=Mock(), status_pub=Mock(),
                           get_clock=Mock())
    node.report = lambda *args: FloorObserver.report(node, *args)
    node.fresh = lambda: FloorObserver.fresh(node)

    def verify(state, level):
        report = node.status_pub.publish.call_args.args[0]
        assert (report.status[0].message, report.status[0].level) == (state, level)
        if node.last_header:
            assert report.header == node.last_header

    FloorObserver.check_camera(node)
    verify('waiting_for_camera', DiagnosticStatus.STALE)
    frame = np.full((240, 320, 3), 165, np.uint8)
    msg = CompressedImage(format='jpeg')
    msg.header.frame_id = 'camera'
    msg.header.stamp = Time(seconds=10).to_msg()
    node.get_clock().now.return_value = Time(seconds=10.2)
    for state, level in [('clear', DiagnosticStatus.OK), ('blocked', DiagnosticStatus.WARN)]:
        msg.data = cv2.imencode('.jpg', frame)[1].tobytes()
        FloorObserver.on_image(node, msg)
        verify(state, level)
        frame[110:175, 130:190] = 30
    node.get_clock().now.return_value = Time(seconds=12)
    FloorObserver.check_camera(node)
    verify('stale_frame', DiagnosticStatus.STALE)
    FloorObserver.on_image(node, msg)
    verify('stale_frame', DiagnosticStatus.STALE)
    msg.header.stamp = Time(seconds=12).to_msg()
    saved = bytes(msg.data)
    msg.data = b'broken'
    FloorObserver.on_image(node, msg)
    verify('invalid_image', DiagnosticStatus.ERROR)
    msg.data = saved
    FloorObserver.on_image(node, msg)
    verify('blocked', DiagnosticStatus.WARN)
