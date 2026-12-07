#!/usr/bin/env python3
"""Visit two floor-level viewpoints and inspect a fresh RGB image at each."""
import math
from pathlib import Path
import tempfile
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import String
import yaml

from room_intent import interpret


class Search(Node):
    def __init__(self):
        super().__init__('find_cube')
        share = Path(get_package_share_directory('robot_sim'))
        self.rooms = yaml.safe_load((share / 'config/rooms.yaml').read_text())
        self.tree = str(share / 'config/search_tree.xml')
        self.mode = self.declare_parameter('interpreter', 'phrases').value
        self.model_url = self.declare_parameter('model_url', 'http://localhost:9931/v1').value
        self.model_name = self.declare_parameter('model_name', 'qwen3-vl-8b-instruct').value
        self.mission = self.declare_parameter('mission', 'workshop').value
        self.previous = None
        self.command = None
        self.busy = False
        self.result = self.create_publisher(String, '/mission/result', 10)
        self.create_subscription(String, '/mission/command', self.on_command, 10)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.frame = None
        self.bridge = CvBridge()
        self.create_subscription(Image, '/camera/image_raw', self.on_image, qos_profile_sensor_data)

    def report(self, text):
        self.get_logger().info('RESULT ' + text)
        self.result.publish(String(data=text))

    def on_command(self, message):
        if self.busy or self.command is not None:
            self.report('BUSY Дождитесь окончания текущего задания.')
        else:
            self.command = message.data

    def on_image(self, image):
        self.frame = image

    def wait(self, future, timeout):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise TimeoutError('Nav2 response timed out')
        return future.result()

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

    def wait_for_navigation(self):
        lifecycle = self.create_client(GetState, 'bt_navigator/get_state')
        deadline = time.monotonic() + 90
        while time.monotonic() < deadline:
            if lifecycle.wait_for_service(timeout_sec=1):
                state = self.wait(lifecycle.call_async(GetState.Request()), 5)
                if state.current_state.id == State.PRIMARY_STATE_ACTIVE:
                    break
                time.sleep(0.25)
        else:
            raise TimeoutError('Nav2 did not activate')
        if not self.client.wait_for_server(timeout_sec=5):
            raise TimeoutError('NavigateToPose unavailable')

    def visit_room(self, room, task):
        for name, (x, y, yaw) in self.rooms[room]['viewpoints'].items():
            goal = NavigateToPose.Goal()
            goal.behavior_tree = self.tree
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            pose = goal.pose.pose
            pose.position.x, pose.position.y = x, y
            pose.orientation.z, pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
            self.get_logger().info(f'Visiting {room}/{name}')
            handle = self.wait(self.client.send_goal_async(goal), 10)
            if not handle.accepted:
                return f'ERROR {room}/{name}: Nav2 rejected the goal'
            try:
                reply = self.wait(handle.get_result_async(), 180)
            except TimeoutError:
                self.wait(handle.cancel_goal_async(), 5)
                raise
            if reply.status != GoalStatus.STATUS_SUCCEEDED:
                if reply.result.error_code == ComputePathToPose.Result.NO_VALID_PATH:
                    return f'UNREACHABLE {room}/{name}'
                return f'ERROR {room}/{name}: Nav2 {reply.result.error_code} {reply.result.error_msg}'
            if task == 'go':
                return f'ARRIVED {room}/{name}'
            try:
                image = self.inspect()
            except TimeoutError as exc:
                return f'ERROR {room}/{name}: {exc}'
            if image is not None:
                path = Path(tempfile.mkdtemp(prefix='robot_sim_evidence_')) / 'green_cube.jpg'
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
        commands = iter(presets[self.mission])
        self.busy = True
        self.wait_for_navigation()
        self.get_logger().info("Диспетчер готов")
        while rclpy.ok():
            text = next(commands, None)
            if text is None:
                self.busy = False
                while self.command is None and rclpy.ok():
                    rclpy.spin_once(self, timeout_sec=0.5)
                if not rclpy.ok():
                    return
                text, self.command = self.command, None
            self.busy = True
            self.get_logger().info(f'Command: {text}')
            try:
                room, task = interpret(text, self.rooms, self.previous, self.mode,
                                       self.model_url, self.model_name)
            except OSError as exc:
                self.report(f'MODEL_ERROR {exc}')
                continue
            except (ValueError, KeyError, TypeError, IndexError) as exc:
                self.report(f'CLARIFY {exc}')
                continue
            self.previous = task
            self.report(self.visit_room(room, task))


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
