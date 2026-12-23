"""Monitor odometry during search turns and reconcile failed navigation goals."""
import math
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_action_status_default
from rclpy.time import Time


ACTIVE = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING, GoalStatus.STATUS_CANCELING)
TERMINAL = (GoalStatus.STATUS_CANCELED, GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_SUCCEEDED)
SPIN_ODOM_TIMEOUT = 0.4  # ~8 encoder reports at 19 Hz, measured on the receiving PC.


class NavigationGuard:
    def __init__(self, node):
        self.node = node
        self.paths = {}
        self.navigations = {}
        self.cancel = node.create_client(CancelGoal, 'follow_path/_action/cancel_goal')
        self.path_status = node.create_subscription(
            GoalStatusArray, 'follow_path/_action/status', self.on_paths,
            qos_profile_action_status_default)
        node.create_subscription(GoalStatusArray, 'navigate_to_pose/_action/status',
                                 self.on_navigation, qos_profile_action_status_default)
        self.anchor = None
        self.last_stamp = 0
        self.last_received = None
        node.create_subscription(Odometry, '/odom', self.on_odom, 1)

    def on_paths(self, msg):
        self.paths = {bytes(s.goal_info.goal_id.uuid): s for s in msg.status_list}

    def on_navigation(self, msg):
        self.navigations = {bytes(s.goal_info.goal_id.uuid): s for s in msg.status_list}

    def on_odom(self, msg):
        stamp = Time.from_msg(msg.header.stamp).nanoseconds
        if stamp <= self.last_stamp:
            return
        twist = msg.twist.twist
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = 2 * math.atan2(q.z, q.w)
        # Older firmware can report positions without wheel speed.
        if not all(math.isfinite(v) for v in (p.x, p.y, q.z, q.w, twist.linear.x, twist.angular.z)):
            self.anchor = None
            return
        if abs(twist.linear.x) > .005 or abs(twist.angular.z) > .03:
            self.anchor = None
        elif (self.anchor is None or stamp - self.last_stamp > 250_000_000
              or math.hypot(p.x-self.anchor[1], p.y-self.anchor[2]) > .003
              or abs(math.remainder(yaw-self.anchor[3], 2*math.pi)) > .015):
            self.anchor = stamp, p.x, p.y, yaw
        self.last_stamp = stamp
        self.last_received = time.monotonic()

    def spin_odom_fresh(self):
        # WSL time can step backwards. Use elapsed local time for the dropout
        # and a separate, looser header check to reject delayed DDS traffic.
        if self.last_received is None or time.monotonic() - self.last_received >= SPIN_ODOM_TIMEOUT:
            return False
        age = self.node.get_clock().now().nanoseconds - self.last_stamp
        return -100_000_000 <= age < 1_000_000_000

    def require_spin_odom(self):
        """Require advancing feedback before sending a Spin goal."""
        baseline = self.last_stamp
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            self.node.check_cancel()
            if self.last_stamp > baseline and self.spin_odom_fresh():
                return
            rclpy.spin_once(self.node, timeout_sec=.05)
        raise RuntimeError('Поворот не начат, нет свежей одометрии /odom')

    def wait_spin_result(self, handle, result, timeout):
        """Cancel only this Spin goal on data loss. Await a terminal response."""
        deadline = time.monotonic() + timeout
        while not result.done():
            if self.node.cancel_requested:
                # The operator's stop callback already requested cancellation.
                return self.node.wait(result, 2)
            fresh = self.spin_odom_fresh()
            if not fresh or time.monotonic() >= deadline:
                reason = ('Потеря одометрии /odom' if not fresh
                          else 'Истекло время ожидания Spin')
                handle.cancel_goal_async()
                self.node.stage(f'{reason}, отменяю поворот')
                try:
                    reply = self.node.wait(result, 2)
                except TimeoutError as exc:
                    raise TimeoutError(f'{reason}, завершение Spin не подтверждено') from exc
                if reply.status not in TERMINAL:
                    raise TimeoutError(f'{reason}, завершение Spin не подтверждено')
                raise RuntimeError(f'{reason}, поиск прерван')
            rclpy.spin_once(self.node, timeout_sec=.05)
        return result.result()

    def cancel_path(self, status):
        self.node.stage('Отмена незавершённого FollowPath')
        if not self.cancel.wait_for_service(timeout_sec=.5):
            raise TimeoutError('Сервис отмены FollowPath недоступен')
        request = CancelGoal.Request()
        # A nonzero timestamp would also cancel older goals.
        request.goal_info.goal_id = status.goal_info.goal_id
        response = self.node.wait(self.cancel.call_async(request), 1)
        if response.return_code not in (CancelGoal.Response.ERROR_NONE,
                                        CancelGoal.Response.ERROR_GOAL_TERMINATED):
            raise TimeoutError('Контроллер не подтвердил запрос отмены FollowPath')

    def stop_after_failure(self, handle):
        """Check terminal action status and fresh stationary odometry before retry."""
        own_id = bytes(handle.goal_id.uuid)
        started = Time.from_msg(handle.stamp).nanoseconds
        failed = self.node.get_clock().now().nanoseconds
        deadline = time.monotonic() + 5
        pending = set()
        self.anchor = None
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=.05)
            if any(key != own_id and status.status in ACTIVE
                   for key, status in self.navigations.items()):
                raise TimeoutError('Другая цель Nav2 активна, остановка не подтверждена')
            for key, status in self.paths.items():
                if status.status not in ACTIVE or key in pending:
                    continue
                accepted = Time.from_msg(status.goal_info.stamp).nanoseconds
                if not started <= accepted <= failed or not any(key):
                    raise TimeoutError('Посторонняя цель FollowPath, повтор запрещён')
                pending.add(key)
                if status.status != GoalStatus.STATUS_CANCELING:
                    self.cancel_path(status)
            if any(key not in self.paths or self.paths[key].status not in TERMINAL
                   for key in pending):
                self.anchor = None
                continue
            if self.path_status.get_publisher_count() == 0:
                self.anchor = None
                continue
            if self.anchor is None or self.anchor[0] <= failed:
                self.anchor = None
                continue
            age = self.node.get_clock().now().nanoseconds - self.last_stamp
            if 0 <= age < 1_000_000_000 and self.last_stamp - self.anchor[0] >= 400_000_000:
                return any(self.paths[key].status == GoalStatus.STATUS_CANCELED for key in pending)
        raise TimeoutError('Остановка не подтверждена по FollowPath и /odom, поиск прерван')
