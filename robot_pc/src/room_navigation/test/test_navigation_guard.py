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


def odom_at(seconds):
    msg = Odometry()
    msg.header.stamp = Time(seconds=seconds).to_msg()
    msg.pose.pose.orientation.w = 1.
    return msg


@pytest.mark.parametrize('stamp', [8., 10.5])
def test_bad_header_time_prevents_spin(stamp):
    from room_navigation.room_search import HardwareDispatcher
    node, guard, _, _ = setup_guard()
    node.guard = guard

    def stale(*args, **kwargs):
        guard.on_odom(odom_at(stamp))

    with patch('room_navigation.navigation_guard.rclpy.spin_once', side_effect=stale), \
            patch('room_navigation.navigation_guard.time.monotonic',
                  side_effect=[0, .1, .2, .3, .4, 1.1]):
        with pytest.raises(RuntimeError, match='Поворот не начат'):
            HardwareDispatcher.turn(node, .79)
    node.spin_client.send_goal_async.assert_not_called()


@pytest.mark.parametrize('confirmed', [True, False])
def test_frozen_encoder_stamp_cancels_spin_even_if_pc_clock_steps_back(confirmed):
    node, guard, _, _ = setup_guard()
    node.guard = guard
    node.cancel_requested = False
    node.active_goal = None
    goal = Mock()
    result = goal.get_result_async.return_value
    result.done.return_value = False
    if confirmed:
        node.wait.return_value = SimpleNamespace(status=GoalStatus.STATUS_CANCELED)
    else:
        node.wait.side_effect = TimeoutError()
    elapsed = 0.

    def advance(*args, **kwargs):
        nonlocal elapsed
        elapsed += kwargs['timeout_sec']
        # The wall clock steps back, the same old message keeps arriving.
        node.get_clock.return_value.now.return_value = Time(seconds=9.6)
        guard.on_odom(odom_at(9.55))

    with patch('room_navigation.navigation_guard.rclpy.spin_once', side_effect=advance), \
            patch('room_navigation.navigation_guard.time.monotonic', side_effect=lambda: elapsed):
        guard.on_odom(odom_at(9.55))
        with pytest.raises(RuntimeError if confirmed else TimeoutError, match='/odom'):
            RoomDispatcher.action_result(node, goal, 20, monitor_spin=True)
    assert .4 <= elapsed <= .46
    goal.cancel_goal_async.assert_called_once()
    node.wait.assert_called_once_with(result, 2)
    assert node.active_goal is None


def test_advancing_feedback_allows_turn_and_centering():
    from room_navigation.room_search import HardwareDispatcher
    node, guard, _, _ = setup_guard()
    node.guard = guard
    node.cancel_requested = False
    node.action_result = RoomDispatcher.action_result.__get__(node)
    handle = node.wait.return_value = Mock()
    result = handle.get_result_async.return_value
    result.done.side_effect = [False] * 20 + [True]
    result.result.return_value = SimpleNamespace(
        status=GoalStatus.STATUS_SUCCEEDED, result=SimpleNamespace(error_code=0))
    elapsed = 0.

    def advance(*args, **kwargs):
        nonlocal elapsed
        elapsed += kwargs['timeout_sec']
        node.get_clock.return_value.now.return_value = Time(seconds=10+elapsed)
        guard.on_odom(odom_at(9.54+elapsed))

    with patch('room_navigation.navigation_guard.rclpy.spin_once', side_effect=advance), \
            patch('room_navigation.navigation_guard.time.monotonic', side_effect=lambda: elapsed):
        HardwareDispatcher.turn(node, -.17)
    assert elapsed >= 1
    handle.cancel_goal_async.assert_not_called()
    assert node.active_goal is None


def test_no_odometry_never_sends_spin():
    from room_navigation.room_search import HardwareDispatcher
    node, guard, _, _ = setup_guard()
    node.guard = guard
    with patch('room_navigation.navigation_guard.rclpy.spin_once'), \
            patch('room_navigation.navigation_guard.time.monotonic', side_effect=[0, .1, 1.1]):
        with pytest.raises(RuntimeError, match='нет свежей одометрии'):
            HardwareDispatcher.turn(node, .79)
    node.spin_client.send_goal_async.assert_not_called()


def test_operator_stop_during_monitored_spin_cancels_once():
    node, guard, _, _ = setup_guard()
    node.guard = guard
    node.any_object = node.busy = True
    node.cancel_requested = False
    node.check_cancel = RoomDispatcher.check_cancel.__get__(node)
    handle = Mock()
    handle.get_result_async.return_value.done.return_value = False
    guard.on_odom(odom_at(10))

    def stop(*args, **kwargs):
        RoomDispatcher.on_command(node, SimpleNamespace(data='Стоп'))

    with patch('room_navigation.navigation_guard.rclpy.spin_once', side_effect=stop):
        with pytest.raises(MissionCanceled):
            RoomDispatcher.action_result(node, handle, 20, monitor_spin=True)
    handle.cancel_goal_async.assert_called_once()
    assert node.active_goal is None
