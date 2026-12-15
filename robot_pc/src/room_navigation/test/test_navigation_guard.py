"""Simulate delayed controller results and encoder feedback without moving hardware."""
from types import SimpleNamespace
from unittest.mock import Mock, patch

from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import pytest
from rclpy.time import Time

from room_navigation.dispatcher import MissionCanceled, RoomDispatcher
from room_navigation.navigation_guard import NavigationGuard


def status(goal_id, seconds, state):
    item = GoalStatus(status=state)
    item.goal_info.goal_id.uuid[0] = goal_id
    item.goal_info.stamp = Time(seconds=seconds).to_msg()
    return item


def setup_guard():
    node = Mock()
    node.get_clock.return_value.now.return_value = Time(seconds=10)
    node.wait.return_value = CancelGoal.Response()
    guard = NavigationGuard(node)
    handle = status(1, 5, GoalStatus.STATUS_ABORTED).goal_info
    path = status(2, 6, GoalStatus.STATUS_EXECUTING)
    guard.on_paths(GoalStatusArray(status_list=[path]))
    return node, guard, handle, path


def test_cancel_only_matching_path_and_wait_for_terminal_and_stationary():
    node, guard, handle, path = setup_guard()
    ticks = iter(range(1, 20))

    def advance(*args, **kwargs):
        tick = next(ticks)
        if tick == 6:
            path.status = GoalStatus.STATUS_CANCELED
            guard.on_paths(GoalStatusArray(status_list=[path]))
        now = Time(seconds=10, nanoseconds=tick*100_000_000)
        node.get_clock.return_value.now.return_value = now
        odom = Odometry()
        odom.header.stamp = now.to_msg()
        if tick == 8:
            odom.pose.pose.position.x = .02
        guard.on_odom(odom)

    with patch('room_navigation.navigation_guard.rclpy.spin_once', side_effect=advance):
        assert guard.stop_after_failure(handle)
    assert guard.last_stamp >= 11_300_000_000
    guard.cancel.call_async.assert_called_once()
    request = guard.cancel.call_async.call_args.args[0]
    assert request.goal_info.goal_id == path.goal_info.goal_id
    assert Time.from_msg(request.goal_info.stamp).nanoseconds == 0


def test_stale_feedback_blocks_retry():
    node, guard, handle, path = setup_guard()
    with patch('room_navigation.navigation_guard.rclpy.spin_once'), \
            patch('room_navigation.navigation_guard.time.monotonic', side_effect=[0, 1, 6]):
        with pytest.raises(TimeoutError, match='не подтверждена'):
            guard.stop_after_failure(handle)


def test_other_navigation_is_not_canceled():
    node, guard, handle, path = setup_guard()
    guard.on_navigation(GoalStatusArray(status_list=[status(3, 9, GoalStatus.STATUS_EXECUTING)]))
    with patch('room_navigation.navigation_guard.rclpy.spin_once'):
        with pytest.raises(TimeoutError, match='Другая цель'):
            guard.stop_after_failure(handle)
    guard.cancel.call_async.assert_not_called()


@pytest.mark.parametrize('canceled, attempts', [(True, 2), (False, 1)])
def test_abort_without_error_code_has_bounded_retry(canceled, attempts):
    node = Mock()
    node.tree = ''
    node.goal_pose.return_value = PoseStamped()
    node.guard.stop_after_failure.return_value = canceled
    node.action_result.return_value = SimpleNamespace(
        status=GoalStatus.STATUS_ABORTED, result=SimpleNamespace(error_code=0, error_msg=''))
    error = RoomDispatcher.navigate(node, 'bedroom', 'view_4', [1., 2., 0.])
    assert node.client.send_goal_async.call_count == attempts
    assert 'без описания' in error


def test_operator_cancel_never_retries():
    node = Mock()
    node.tree = ''
    node.goal_pose.return_value = PoseStamped()
    node.action_result.side_effect = MissionCanceled()
    with pytest.raises(MissionCanceled):
        RoomDispatcher.navigate(node, 'bedroom', 'view_4', [1., 2., 0.])
    node.guard.stop_after_failure.assert_called_once()
    node.client.send_goal_async.assert_called_once()
