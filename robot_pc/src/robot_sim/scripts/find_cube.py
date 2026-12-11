#!/usr/bin/env python3
"""Visit the simulated room viewpoints and inspect a fresh RGB image at each."""
from pathlib import Path
import tempfile
import time

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.qos import qos_profile_sensor_data
from room_navigation.dispatcher import RoomDispatcher
from room_navigation.snapshot import snapshot_directory
from sensor_msgs.msg import Image


class Search(RoomDispatcher):
    def __init__(self):
        share = Path(get_package_share_directory('robot_sim'))
        super().__init__('find_cube', catalog=str(share / 'config/rooms.yaml'), search=True)
        self.tree = str(share / 'config/search_tree.xml')
        self.mission = self.declare_parameter('mission', 'workshop').value
        self.directory = snapshot_directory(self)
        self.frame = None
        self.bridge = CvBridge()
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)

    def on_image(self, image):
        self.frame = image

    def inspect(self):
        # Discard in-flight images and allow a short settling interval after arrival.
        after = self.get_clock().now().nanoseconds + 300_000_000
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.frame is None:
                continue
            stamp = self.frame.header.stamp
            ns = stamp.sec * 10**9 + stamp.nanosec
            if ns >= after and 0 <= self.get_clock().now().nanoseconds - ns < 500_000_000:
                break
        else:
            raise TimeoutError('No fresh camera frame after arrival')
        image = self.bridge.imgmsg_to_cv2(self.frame, desired_encoding='bgr8')
        hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
        mask = cv2.inRange(hsv, (40, 100, 50), (86, 255, 255))
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for contour in sorted(contours, key=cv2.contourArea, reverse=True):
            x, y, w, h = cv2.boundingRect(contour)
            if cv2.contourArea(contour) >= 50 and 0.55 <= w / h <= 1.8:
                cv2.rectangle(image, (x, y), (x+w, y+h), (0, 0, 255), 2)
                return image
        return None

    def visit_room(self, room, task):
        if task == 'go':
            return super().visit_room(room, task)
        for name, pose in self.rooms[room]['viewpoints'].items():
            error = self.navigate(room, name, pose)
            if error:
                return error
            try:
                image = self.inspect()
            except TimeoutError as exc:
                return f'ERROR {room}/{name}: {exc}'
            if image is not None:
                self.directory.mkdir(parents=True, exist_ok=True)
                path = Path(tempfile.mkdtemp(prefix='robot_sim_evidence_', dir=self.directory)) / 'green_cube.jpg'
                if not cv2.imwrite(str(path), image):
                    raise OSError(f'Cannot write {path}')
                return f'FOUND {name} {room} {path}'
        return f'NOT_FOUND {room} inspected all viewpoints'

    def run(self):
        presets = {
            'workshop': ['Поезжай в мастерскую и найди зелёный куб'],
            'two_rooms': ['Поезжай на кухню и найди зелёный куб', 'Теперь проверь мастерскую'],
            'interactive': [],
        }
        super().run(presets[self.mission])


def main():
    rclpy.init()
    node = Search()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
