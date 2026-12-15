"""Capture a fresh JPEG from the Pi camera; use the image stamp for the map pose."""
from datetime import datetime
from math import atan2
from pathlib import Path
import re
import time

from ament_index_python.packages import get_package_prefix
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from robot_camera_interfaces.srv import CaptureImage
from sensor_msgs.msg import CompressedImage
from tf2_ros import Buffer, TransformException, TransformListener
import yaml


def snapshot_directory(node):
    override = node.declare_parameter('snapshot_dir', '').value
    if override:
        return Path(override).expanduser().resolve()
    prefix = Path(get_package_prefix('room_navigation'))
    for root in prefix.parents:
        if (root / 'robot_pc/src/room_navigation/package.xml').is_file():
            return root / 'snapshots'
    raise ValueError('Проект не найден рядом с ROS overlay. Укажите параметр snapshot_dir.')


def snapshot_label(value, fallback):
    # Reserve space for both labels, the timestamp and a collision suffix.
    cleaned = re.sub(r'[^\w-]+', '_', value).strip('_-')
    return cleaned.encode('utf-8')[:110].decode('utf-8', 'ignore').rstrip('_-') or fallback


class RoomCamera:
    def __init__(self, node):
        self.node = node
        default_topic = '/camera/image_raw/compressed'
        self.topic = node.declare_parameter('image_topic', default_topic).value
        default_service = '/camera/capture' if self.topic == default_topic else ''
        service = node.declare_parameter('capture_service', default_service).value
        self.client = node.create_client(CaptureImage, service) if service else None
        self.directory = snapshot_directory(node)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node)

    def capture(self):
        after = self.node.get_clock().now().nanoseconds + 300_000_000
        start = time.monotonic()
        end = start + 8
        if self.client is not None:
            # Allow the chassis to settle and DDS to discover the service.
            while time.monotonic() < start + 1.0:
                if time.monotonic() >= start + .3 and self.client.service_is_ready():
                    break
                rclpy.spin_once(self.node, timeout_sec=.05)
            if self.client.service_is_ready():
                return self._request_image(after, end)
            self.node.get_logger().warning(
                f'Сервис снимков недоступен, использую поток {self.topic}')
        return self._stream_image(after, end)

    def _fresh(self, frame, after):
        stamp = Time.from_msg(frame.header.stamp).nanoseconds
        age = self.node.get_clock().now().nanoseconds - stamp
        if stamp < after or not 0 <= age < 1_000_000_000:
            return False
        data = bytes(frame.data)
        if not (data.startswith(b'\xff\xd8') and data.endswith(b'\xff\xd9')):
            raise ValueError('Камера прислала кадр не в формате JPEG')
        return True

    def _request_image(self, after, end):
        while time.monotonic() < end:
            future = self.client.call_async(CaptureImage.Request())
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=max(0., end-time.monotonic()))
            if not future.done():
                future.cancel()
                raise TimeoutError('Нет ответа сервиса снимков камеры')
            reply = future.result()
            if reply.error:
                raise ValueError(f'Ошибка камеры: {reply.error}')
            if self._fresh(reply.image, after):
                return reply.image
            # A clock offset can put the first frame before the settling deadline.
            time.sleep(.1)
        raise TimeoutError('Сервис камеры вернул устаревшие кадры, проверьте часы Pi и PC')

    def _stream_image(self, after, end):
        frames = []
        subscription = self.node.create_subscription(
            CompressedImage, self.topic, frames.append, qos_profile_sensor_data)
        try:
            while time.monotonic() < end:
                rclpy.spin_once(self.node, timeout_sec=.1)
                if frames and self._fresh(frames[-1], after):
                    return frames[-1]
                frames.clear()
        finally:
            self.node.destroy_subscription(subscription)
        raise TimeoutError('Нет свежего JPEG после остановки')

    def map_pose(self, frame):
        stamp = Time.from_msg(frame.header.stamp)
        pose = None
        end = time.monotonic() + 1
        while time.monotonic() < end:
            try:
                tf = self.tf.lookup_transform('map', 'base_link', stamp).transform
                q = tf.rotation
                yaw = atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
                pose = dict(x_m=tf.translation.x, y_m=tf.translation.y, yaw_rad=yaw)
                break
            except TransformException:
                rclpy.spin_once(self.node, timeout_sec=0.05)
        return pose

    def save(self, frame, pose, *, goal='manual', room='unknown'):
        stamp = Time.from_msg(frame.header.stamp)
        self.directory.mkdir(parents=True, exist_ok=True)
        timestamp = datetime.fromtimestamp(frame.header.stamp.sec).strftime('%Y-%m-%d_%H-%M-%S')
        name = f"{snapshot_label(goal, 'manual')}_{snapshot_label(room, 'unknown')}_{timestamp}"
        directory = self.directory / name
        suffix = 2
        while True:
            try:
                directory.mkdir()
                break
            except FileExistsError:
                directory = self.directory / f'{name}_{suffix}'
                suffix += 1
        path = directory / 'image.jpg'
        path.write_bytes(bytes(frame.data))
        (directory / 'pose.yaml').write_text(yaml.safe_dump(dict(
            stamp_ns=stamp.nanoseconds, camera_frame=frame.header.frame_id,
            reference_frame='map', robot_frame='base_link', pose=pose)))
        if pose is None:
            self.node.get_logger().warning('Снимок сохранён. Нет TF на момент кадра, pose: null')
        return path


def main():
    rclpy.init()
    node = Node('room_snapshot')
    try:
        camera = RoomCamera(node)
        frame = camera.capture()
        print(camera.save(frame, camera.map_pose(frame)), flush=True)
    except (TimeoutError, OSError, ValueError) as exc:
        raise SystemExit(str(exc)) from exc
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
