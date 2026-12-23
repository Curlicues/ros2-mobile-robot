"""Dispatch text commands to named arrival poses in the ROS map frame."""
from concurrent.futures import ThreadPoolExecutor
import math
from pathlib import Path
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import ComputePathToPose, FollowPath, NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
import yaml

from .navigation_guard import NavigationGuard
from .room_intent import parse_mission


def load_rooms(path, *, require_arrival=True):
    rooms = yaml.safe_load(Path(path).read_text(encoding='utf-8'))
    if not isinstance(rooms, dict) or not rooms:
        raise ValueError(f'Empty or invalid room catalog: {path}')
    names = set()
    for room, spec in rooms.items():
        if not isinstance(spec, dict):
            raise ValueError(f'Invalid entry for {room}')
        aliases = spec.get('aliases')
        if not isinstance(aliases, list) or not aliases:
            raise ValueError(f'Missing aliases for {room}')
        for alias in aliases:
            if not isinstance(alias, str) or not alias.strip() or alias in names:
                raise ValueError(f'Invalid or ambiguous alias {alias!r} for {room}')
            names.add(alias)
        poses = spec.get('viewpoints')
        if not isinstance(poses, dict) or not poses or (require_arrival and 'arrival' not in poses):
            raise ValueError(f'Missing viewpoint for {room} in {path}')
        for name, pose in poses.items():
            if not (isinstance(pose, list) and len(pose) == 3 and
                    all(type(v) in (float, int) and math.isfinite(v) for v in pose)):
                raise ValueError(f'{room}/{name}: expected finite [x, y, yaw]')
    return rooms


class MissionCanceled(Exception):
    """The operator requested cancellation of the current mission."""


class RoomDispatcher(Node):
    def __init__(self, node_name='room_dispatcher', *, catalog='', search=False, any_object=False):
        super().__init__(node_name)
        path = self.declare_parameter('rooms_file', catalog).value
        if not path:
            raise ValueError('Set rooms_file to the room catalog for the active map')
        self.rooms = load_rooms(path, require_arrival=not search)
        self.any_object = any_object
        self.search = search or any_object
        self.tree = ''  # Use the configured Nav2 navigation tree.
        self.mode = self.declare_parameter('interpreter', 'llm' if any_object else 'phrases').value
        self.model_url = self.declare_parameter('model_url', 'http://localhost:9931/v1').value
        self.model_name = self.declare_parameter('model_name', 'qwen3-vl-8b-instruct').value
        self.previous = None
        self.cancel_requested = False
        self.active_goal = None
        self.command = None
        self.busy = False
        self.guard = NavigationGuard(self) if any_object else None
        status_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '/mission/status', status_qos)
        self.result = self.create_publisher(String, '/mission/result', 10)
        self.create_subscription(String, '/mission/command', self.on_command, 10)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

    def stage(self, text):
        self.get_logger().info(text)
        self.status_pub.publish(String(data=text))

    def report(self, text):
        if text.startswith('BUSY'):
            self.get_logger().info(text)
        else:
            self.stage('RESULT ' + text)
        self.result.publish(String(data=text))

    def on_command(self, message):
        if self.any_object and message.data.strip().casefold().rstrip('.!') in (
                'стоп', 'отмена', 'отмени поиск', 'stop', 'cancel'):
            if self.busy:
                self.cancel_requested = True
                if self.active_goal is not None:
                    self.active_goal.cancel_goal_async()
            else:
                self.command = None
                self.report('CANCELED Нет активного задания')
            return
        if self.busy or self.command is not None:
            self.report('BUSY Дождитесь окончания текущего задания.')
        else:
            self.command = message.data

    def wait(self, future, timeout):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise TimeoutError('Nav2 response timed out')
        return future.result()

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

    def goal_pose(self, pose_values):
        x, y, yaw = pose_values
        target = PoseStamped()
        target.header.frame_id = 'map'
        target.header.stamp = self.get_clock().now().to_msg()
        pose = target.pose
        pose.position.x, pose.position.y = float(x), float(y)
        pose.orientation.z, pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        return target

    def check_cancel(self):
        if self.cancel_requested:
            raise MissionCanceled()

    def model_call(self, function, *args, **kwargs):
        # Keep processing operator commands while the HTTP client waits.
        self.check_cancel()
        if self.mode != 'llm':
            return function(*args, **kwargs)
        with ThreadPoolExecutor(max_workers=1) as pool:
            future = pool.submit(function, *args, **kwargs)
            while not future.done():
                rclpy.spin_once(self, timeout_sec=0.1)
            self.check_cancel()
            return future.result()

    def action_result(self, handle, timeout, *, monitor_spin=False):
        self.active_goal = handle
        try:
            if self.cancel_requested:
                handle.cancel_goal_async()
            result = handle.get_result_async()
            if monitor_spin:
                reply = self.guard.wait_spin_result(handle, result, timeout)
                self.check_cancel()
                return reply
            try:
                reply = self.wait(result, timeout)
            except TimeoutError:
                self.wait(handle.cancel_goal_async(), 5)
                reply = self.wait(result, 10)
                if reply.status == GoalStatus.STATUS_CANCELED:
                    self.check_cancel()
                    raise RuntimeError('Nav2 timeout, goal canceled')
            self.check_cancel()
            return reply
        finally:
            self.active_goal = None

    def navigate(self, room, name, pose_values, *, behavior_tree=None):
        location = f'{room}/{name}'
        goal = NavigateToPose.Goal()
        goal.behavior_tree = self.tree if behavior_tree is None else behavior_tree
        for attempt in range(2):
            self.check_cancel()
            goal.pose = self.goal_pose(pose_values)
            self.stage(f'Переезд {location}' if not attempt else f'Повтор переезда {location}')
            handle = self.wait(self.client.send_goal_async(goal), 10)
            if not handle.accepted:
                return f'ERROR {location}: Nav2 отклонил цель'
            try:
                reply = self.action_result(handle, 180)
            except (MissionCanceled, TimeoutError, RuntimeError):
                if self.guard:
                    self.guard.stop_after_failure(handle)
                raise
            if reply.status == GoalStatus.STATUS_SUCCEEDED:
                return None

            code = reply.result.error_code
            reason = reply.result.error_msg or 'Nav2 прервал навигацию без описания причины'
            if code:
                reason = f'{reason} (код {code})'
            self.stage(f'{location}: {reason}. Проверяю остановку')
            canceled_path = self.guard and self.guard.stop_after_failure(handle)
            if canceled_path:
                reason += '. Незавершённый FollowPath отменён'
            self.check_cancel()
            if code == ComputePathToPose.Result.NO_VALID_PATH:
                return f'UNREACHABLE {location}'
            transient = code in (ComputePathToPose.Result.TIMEOUT,
                                 FollowPath.Result.CONTROLLER_TIMED_OUT)
            retryable = transient or (code == 0 and canceled_path)
            if attempt or not self.guard or reply.status != GoalStatus.STATUS_ABORTED or not retryable:
                return f'ERROR {location}: {reason}'

    def visit_room(self, room, task):
        poses = self.rooms[room]['viewpoints']
        # The original simulation catalog uses its first observation pose for arrival.
        name = 'arrival' if 'arrival' in poses else next(iter(poses))
        error = self.navigate(room, name, poses[name])
        return error or f'ARRIVED {room}/{name}'

    def execute(self, mission):
        task = 'find_cube' if mission.action == 'find' else 'go'
        return self.visit_room(mission.room, task)

    def run(self, commands=()):
        commands = iter(commands)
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
            self.cancel_requested = False
            self.stage(f'Обработка команды: {text}')
            try:
                mission = self.model_call(
                    parse_mission, text, self.rooms, self.previous, self.mode, self.model_url,
                    self.model_name, search=self.search, any_object=self.any_object)
            except MissionCanceled:
                self.report('CANCELED')
                continue
            except OSError as exc:
                self.report(f'MODEL_ERROR {exc}')
                continue
            except (ValueError, KeyError, TypeError, IndexError) as exc:
                self.report(f'CLARIFY {exc}')
                continue
            self.previous = mission
            try:
                self.report(self.execute(mission))
            except MissionCanceled:
                self.report(f'CANCELED {mission.room}')
            except TimeoutError as exc:
                # A lost action response can leave the goal active on the server.
                self.report(f'ERROR {mission.room}: {exc}')
                return
            except (OSError, ValueError, RuntimeError) as exc:
                self.report(f'ERROR {mission.room}: {exc}')


def main():
    rclpy.init()
    from .room_search import HardwareDispatcher
    node = HardwareDispatcher()
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
