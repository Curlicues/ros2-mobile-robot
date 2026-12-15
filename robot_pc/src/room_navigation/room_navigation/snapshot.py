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
        topic = node.declare_parameter('image_topic', '/camera/image_raw/compressed').value
        self.directory = snapshot_directory(node)
        self.frame = None
        self.sub = node.create_subscription(CompressedImage, topic, self.on_image, qos_profile_sensor_data)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node)

    def on_image(self, image):
        self.frame = image

    def capture(self):
        after = self.node.get_clock().now().nanoseconds + 300_000_000
        end = time.monotonic() + 8
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if self.frame is None:
                continue
            stamp = Time.from_msg(self.frame.header.stamp).nanoseconds
            if stamp >= after and 0 <= self.node.get_clock().now().nanoseconds - stamp < 1_000_000_000:
                data = bytes(self.frame.data)
                if data.startswith(b'\xff\xd8') and data.endswith(b'\xff\xd9'):
                    return self.frame
                raise ValueError('Камера прислала кадр не в формате JPEG')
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
