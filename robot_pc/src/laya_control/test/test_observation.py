"""Check the model contract, camera timing and observer outputs without hardware."""
from io import BytesIO
from unittest.mock import Mock, patch

from diagnostic_msgs.msg import DiagnosticStatus
from laya_control.laya_node import classify, LayaNode
from PIL import Image as PILImage
import pytest
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, Image


def _frame():
    buf = BytesIO()
    PILImage.new('RGB', (12, 8), 'red').save(buf, format='JPEG')
    msg = CompressedImage(format='jpeg', data=buf.getvalue())
    msg.header.stamp = Time(seconds=10).to_msg()
    msg.header.frame_id = 'camera'
    return msg


def _answer(choice):
    probabilities = {label: 0.6 if label == choice else 0.2
                     for label in ('blocked', 'clear', 'uncertain')}
    return {'answers': {'path': {'choice': choice, 'probabilities': probabilities}}}


@pytest.mark.parametrize('choice', ['clear', 'blocked', 'uncertain'])
def test_observation_uses_original_stamp_and_image(choice):
    node = Mock()
    msg = _frame()
    node.latest = msg
    node.last_stamp = None
    node.max_age = 1.0
    node.get_clock().now.return_value = Time(seconds=10.4)
    node.agent.predict.return_value = _answer(choice)
    node.report.side_effect = lambda *a, **kw: LayaNode.report(node, *a, **kw)

    LayaNode.inspect_latest(node)
    LayaNode.inspect_latest(node)

    node.agent.predict.assert_called_once()
    img = node.agent.predict.call_args.args[0]['image']
    assert img.mode == 'RGB' and img.getpixel((0, 0))[0] > 250
    node.image_pub.publish.assert_called_once_with(msg)
    node.status_pub.publish.assert_called_once()
    report = node.status_pub.publish.call_args.args[0]
    assert report.header == msg.header
    status, = report.status
    assert status.message == choice
    assert status.level == (DiagnosticStatus.OK if choice == 'clear' else DiagnosticStatus.WARN)
    fields = {kv.key: kv.value for kv in status.values}
    assert fields['model_choice'] == choice
    assert {k: float(fields[f'p_{k}']) for k in ('blocked', 'clear', 'uncertain')} == (
        _answer(choice)['answers']['path']['probabilities'])
    assert float(fields['frame_age_ms']) == 400
    assert float(fields['processing_ms']) >= 0


@pytest.mark.parametrize('now', [9, 12])
def test_old_or_future_image_does_not_run_inference(now):
    node = Mock()
    node.latest = _frame()
    node.max_age = 1.0
    node.get_clock().now.return_value = Time(seconds=now)
    LayaNode.inspect_latest(node)
    assert node.report.call_args.args[1:] == (DiagnosticStatus.STALE, 'stale_frame')
    node.agent.predict.assert_not_called()


def test_no_camera_then_late_answer():
    node = Mock()
    node.latest = None
    node.max_age = 1.0
    LayaNode.inspect_latest(node)
    assert node.report.call_args.args[2] == 'waiting_for_camera'
    node.latest = _frame()
    node.get_clock().now.side_effect = [Time(seconds=10.1), Time(seconds=11.2)]
    with patch('laya_control.laya_node.classify', return_value=('clear', {'p_clear': 0.6})):
        LayaNode.inspect_latest(node)
    assert node.report.call_args.args[1:] == (DiagnosticStatus.STALE, 'stale_result')
    assert node.report.call_args.kwargs['frame_age_ms'] == 1200
    assert node.report.call_args.kwargs['model_choice'] == 'clear'
    assert node.report.call_args.kwargs['p_clear'] == 0.6


def test_bad_jpeg_recovers_on_next_frame():
    node = Mock()
    node.latest = _frame()
    node.latest.data = b'broken'
    node.max_age = 1.0
    node.get_clock().now.return_value = Time(seconds=10.1)
    LayaNode.inspect_latest(node)
    assert node.report.call_args.args[1:] == (DiagnosticStatus.ERROR, 'observation_error')
    node.image_pub.publish.assert_not_called()
    msg = _frame()
    msg.header.stamp = Time(seconds=10.1).to_msg()
    LayaNode.on_image(node, msg)
    node.agent.predict.return_value = _answer('clear')
    LayaNode.inspect_latest(node)
    node.image_pub.publish.assert_called_once_with(msg)


def test_raw_bgr_camera_with_row_padding():
    agent = Mock()
    agent.predict.return_value = _answer('blocked')
    msg = Image(width=1, height=2, encoding='bgr8', step=4,
                data=bytes([0, 0, 255, 0, 255, 0, 0, 0]))
    choice, probabilities = classify(agent, msg)
    assert choice == 'blocked' and probabilities['p_blocked'] == 0.6
    image = agent.predict.call_args.args[0]['image']
    assert image.getpixel((0, 0)) == (255, 0, 0)
    assert image.getpixel((0, 1)) == (0, 0, 255)
