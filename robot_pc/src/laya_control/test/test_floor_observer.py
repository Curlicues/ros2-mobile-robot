"""Check the overlay decision for synthetic floor scenes."""
from laya_control.floor_observer import locate, StopPreview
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

    node = SimpleNamespace(preview=StopPreview(), last_header=None, max_age_ns=10**9,
                           max_lead_ns=500_000_000,
                           pub=Mock(), status_pub=Mock(), get_clock=Mock())
    node.report = lambda *args: FloorObserver.report(node, *args)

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
    node.get_clock().now.return_value = Time(seconds=9, nanoseconds=800_000_000)
    FloorObserver.on_image(node, msg)
    verify('blocked', DiagnosticStatus.WARN)
    last_new_ns = node.last_new_ns
    node.last_new_ns -= 2*10**9
    FloorObserver.on_image(node, msg)
    verify('stale_frame', DiagnosticStatus.STALE)
    report = node.status_pub.publish.call_args.args[0]
    assert any(v.value == 'stream_timeout' for v in report.status[0].values)
    node.last_new_ns = last_new_ns
    node.get_clock().now.return_value = Time(seconds=9)
    FloorObserver.on_image(node, msg)
    verify('stale_frame', DiagnosticStatus.STALE)
    report = node.status_pub.publish.call_args.args[0]
    assert {v.key: v.value for v in report.status[0].values} == {
        'stop_preview': 'unknown', 'time_issue': 'future_stamp',
        'frame_age_ms': '-1000.0', 'frame_detection': 'blocked'}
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


def test_recording_keeps_camera_detail_and_scales_markers():
    from types import SimpleNamespace
    from unittest.mock import Mock

    import cv2
    from laya_control.floor_observer import FloorObserver
    from sensor_msgs.msg import CompressedImage

    node = SimpleNamespace(last_header=None, pub=Mock(), report=Mock())
    frame = np.full((480, 640, 3), 165, np.uint8)
    frame[268:350, 260:380] = 30
    # These alternating columns disappear if the analysis image is enlarged for display.
    frame[40:80, 40:80:2] = 0
    frame[40:80, 41:80:2] = 255
    msg = CompressedImage(format='jpeg', data=cv2.imencode('.jpg', frame)[1].tobytes())
    msg.header.frame_id = 'camera'
    msg.header.stamp.sec = 10
    FloorObserver.on_image(node, msg)
    overlay = node.pub.publish.call_args.args[0]
    assert overlay.header == msg.header
    assert node.frame_detection == 'blocked'
    image = cv2.imdecode(np.frombuffer(overlay.data, np.uint8), cv2.IMREAD_COLOR)
    assert image.shape == frame.shape
    assert image[48:72, 48:72].std() > 100
    # Allow for edge blur during detection and JPEG colour subsampling.
    left = image[300, 256:265].astype(int)
    far = image[236:245, 340].astype(int)
    assert (left[:, 2] - left[:, 0]).max() > 120  # Red obstacle box.
    assert (far[:, 0] - far[:, 2]).max() > 100  # Cyan corridor.


def test_stop_preview_requires_distinct_recent_clear_frames():
    preview = StopPreview()
    states = [('clear', 1), ('clear', 1), ('clear', 2), ('clear', 3), ('blocked', 4),
              ('clear', 5), ('clear', 6), ('clear', 10), ('clear', 11), ('clear', 12),
              ('stale_frame', 12), ('clear', 13), ('invalid_image', 14)]
    assert [preview.update(state, stamp, 2) for state, stamp in states] == [
        'hold', 'hold', 'hold', 'pass', 'stop', 'hold', 'hold', 'hold', 'hold',
        'pass', 'unknown', 'hold', 'unknown']


def test_calibrated_preview_at_tape_rows():
    from laya_control.floor_observer import contact_scale
    for row, expected in [(120, 1.), (132, .5), (140, .25), (158, 0.)]:
        assert contact_scale([(160, row)], (240, 320)) == expected
    assert contact_scale([(5, 154)], (240, 320)) == .5
