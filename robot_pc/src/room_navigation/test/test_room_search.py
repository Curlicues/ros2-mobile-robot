import io
import json
import math
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest
import yaml
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage

from room_navigation.room_intent import Mission, parse_mission
from room_navigation.room_search import HardwareDispatcher, Observation, parse_observation
from room_navigation.snapshot import RoomCamera

ROOMS = {'bedroom': {'aliases': ['спальню'], 'viewpoints': {'arrival': [1, 2, 0]}}}
TARGET = Mission('bedroom', 'find', 'красный мяч')


def completion(value):
    return io.BytesIO(json.dumps({'choices': [{'message': {'content': json.dumps(value)}}]}).encode())


def test_model_contract():
    reply = completion({'room': 'bedroom', 'action': 'find', 'object': 'красный мяч'})
    with patch('room_navigation.room_intent.urlopen', return_value=reply) as send:
        intent = parse_mission('Посмотри, есть ли в спальне красный мяч', ROOMS, None,
                               'llm', 'http://mock/v1', 'test', search=True, any_object=True)
    assert intent == TARGET
    form = json.loads(send.call_args.args[0].data)['response_format']
    assert form['type'] == 'json_schema' and form['json_schema']['strict']
    schema = form['json_schema']['schema']
    assert schema['properties']['room']['enum'] == ['bedroom', None]
    assert set(schema['required']) == {'room', 'action', 'object'}


@pytest.mark.parametrize('reply', [
    {'room': 'cellar', 'action': 'go', 'object': None},
    {'room': 'bedroom', 'action': 'find', 'object': ' '},
    {'room': None, 'action': 'clarify', 'object': None},
    {'room': 'bedroom', 'action': 'go', 'object': 'мяч'},
    {'room': 'bedroom', 'action': 'go', 'object': None, 'x': 7},
])
def test_bad_model_intent(reply):
    with patch('room_navigation.room_intent.urlopen', return_value=completion(reply)):
        with pytest.raises((ValueError, OSError)):
            parse_mission('команда', ROOMS, None, 'llm', 'http://mock/v1', 'test',
                          search=True, any_object=True)


def make_dispatcher():
    node = Mock()
    node.rooms = ROOMS
    node.multi_search = False
    node.checked_path = []
    node.scan = HardwareDispatcher.scan.__get__(node)
    node.search_positions = HardwareDispatcher.search_positions.__get__(node)
    node.model_call.side_effect = lambda function, *args: function(*args)
    node.views = 8
    node.search_tree = "/search_arrival.xml"
    node.navigate.return_value = None
    return node


@pytest.mark.parametrize('outcomes,expected,turns', [
    (['full'], 'FOUND', 0), (['absent', 'full'], 'FOUND', 1),
    (['absent']*8, 'NOT_FOUND', 7), (['uncertain']+['absent']*7, 'INCONCLUSIVE', 7),
])
def test_search_at_one_position(outcomes, expected, turns):
    node = make_dispatcher()
    node.inspect.side_effect = [Observation(status, 0.5 if status == 'full' else None)
                                for status in outcomes]
    result = HardwareDispatcher.execute(node, TARGET)
    assert result.split()[0] == expected
    node.navigate.assert_called_once_with('bedroom', 'arrival', [1, 2, 0],
                                          behavior_tree=node.search_tree)
    assert node.turn.call_count == turns
    assert node.camera.capture.call_count == turns + 1
    assert node.camera.save.call_count == (expected == 'FOUND')


def test_failed_arrival_or_camera_never_starts_spin():
    node = make_dispatcher()
    node.navigate.return_value = 'UNREACHABLE bedroom/arrival'
    assert HardwareDispatcher.execute(node, TARGET).startswith('UNREACHABLE')
    node.camera.capture.assert_not_called()
    node.navigate.return_value = None
    node.camera.capture.side_effect = TimeoutError('no camera')
    assert HardwareDispatcher.execute(node, TARGET).startswith('ERROR')
    node.turn.assert_not_called()


def test_failed_spin_stops_inspection():
    node = make_dispatcher()
    node.inspect.return_value = Observation('absent')
    node.turn.side_effect = RuntimeError('COLLISION_AHEAD')
    with pytest.raises(RuntimeError):
        HardwareDispatcher.execute(node, TARGET)
    node.camera.capture.assert_called_once()


def test_snapshot_uses_tf_at_image_time_and_keeps_jpeg(tmp_path):
    camera = Mock()
    camera.directory = tmp_path
    frame = CompressedImage()
    frame.header.stamp = Time(seconds=23).to_msg()
    frame.header.frame_id = 'camera'
    frame.data = [255, 216, 255, 217]
    tf = SimpleNamespace(translation=SimpleNamespace(x=1.5, y=2.5),
                         rotation=SimpleNamespace(x=0., y=0., z=0., w=1.))
    camera.tf.lookup_transform.return_value.transform = tf
    pose = RoomCamera.map_pose(camera, frame)
    camera.tf.lookup_transform.assert_called_once_with('map', 'base_link', Time.from_msg(frame.header.stamp))
    path = RoomCamera.save(camera, frame, pose)
    assert path.parent.parent == tmp_path
    assert path.parent.name.startswith('manual_unknown_')
    assert path.read_bytes() == bytes(frame.data)
    info = yaml.safe_load((path.parent / 'pose.yaml').read_text())
    assert info['stamp_ns'] == 23_000_000_000
    assert info['pose'] == dict(x_m=1.5, y_m=2.5, yaw_rad=0.)


@pytest.mark.parametrize('box', [
    [10, 300, 450, 700], [300, 10, 700, 450],
    [550, 300, 990, 700], [300, 550, 700, 990],
])
def test_full_label_near_any_edge_counts_as_partial(box):
    assert parse_observation({'status': 'full', 'bbox': box}).status == 'partial'


@pytest.mark.parametrize('box', [[800, 100, 400, 900], [], [10, 10, 1010, 900],
                                 [0.2, 0.1, 0.8, 0.9]])
def test_invalid_box(box):
    with pytest.raises(OSError):
        parse_observation({'status': 'full', 'bbox': box})


@pytest.mark.parametrize('center,angle', [(0.15, 20), (0.85, -20)])
def test_fragment_triggers_turn_and_new_image(center, angle):
    node = make_dispatcher()
    node.camera.capture.side_effect = ['first', 'second']
    node.camera.map_pose.side_effect = ['pose1', 'pose2']
    node.inspect.side_effect = [Observation('partial', center), Observation('full', 0.5)]
    assert HardwareDispatcher.execute(node, TARGET).startswith('FOUND')
    node.turn.assert_called_once_with(pytest.approx(math.radians(angle)))
    node.camera.save.assert_called_once_with('second', 'pose2', goal=TARGET.target, room='bedroom')


def test_best_fully_visible_frame_is_kept():
    node = make_dispatcher()
    node.camera.capture.side_effect = ['first', 'second', 'third']
    node.camera.map_pose.side_effect = ['pose1', 'pose2', 'pose3']
    node.inspect.side_effect = [Observation('full', 0.2), Observation('full', 0.37),
                                Observation('partial', 0.5)]
    assert HardwareDispatcher.execute(node, TARGET).startswith('FOUND')
    node.camera.save.assert_called_once_with('second', 'pose2', goal=TARGET.target, room='bedroom')


def test_incomplete_object_only_resumes_planned_scan():
    node = make_dispatcher()
    node.inspect.side_effect = [Observation('partial', 0.9), Observation('absent'),
                                *[Observation('partial', 0.5)] * 7]
    assert HardwareDispatcher.execute(node, TARGET).startswith('INCONCLUSIVE')
    angles = [math.degrees(call.args[0]) for call in node.turn.call_args_list]
    assert angles == pytest.approx([-20, 65] + [45] * 6)
    node.camera.save.assert_not_called()


def multi_dispatcher():
    node = make_dispatcher()
    node.multi_search = True
    node.rooms = {'bedroom': dict(ROOMS['bedroom'], boundary=[[0, 0], [5, 0], [5, 4], [0, 4]])}
    node.grid.info.width = 100
    node.grid.info.height = 80
    node.grid.info.resolution = .05
    node.grid.header.frame_id = 'map'
    node.grid.data = [0] * 8000
    node.grid.info.origin.position = SimpleNamespace(x=0., y=0.)
    node.grid.info.origin.orientation = SimpleNamespace(x=0., y=0., z=0., w=1.)
    return node


def test_search_skips_unreachable_and_stops_at_first_match():
    node = multi_dispatcher()
    node.path_available.side_effect = [False, True]
    node.inspect.side_effect = [Observation('absent')]*8 + [Observation('full', .5)]
    result = HardwareDispatcher.execute(node, TARGET)
    assert result.startswith('FOUND bedroom/view_3')
    assert node.navigate.call_count == 2
    assert node.camera.save.call_count == 1
    assert node.show_progress.call_args.args[2][:3] == ['visited', 'skipped', 'visited']


def test_search_with_skipped_positions_is_incomplete():
    node = multi_dispatcher()
    node.path_available.return_value = False
    node.inspect.return_value = Observation('absent')
    assert HardwareDispatcher.execute(node, TARGET).startswith('INCONCLUSIVE bedroom:')
    node.navigate.assert_called_once()


def test_cancel_active_nav2_goal():
    from room_navigation.dispatcher import MissionCanceled, RoomDispatcher
    node = make_dispatcher()
    node.busy = True
    node.cancel_requested = False
    node.check_cancel = RoomDispatcher.check_cancel.__get__(node)
    handle = Mock()
    node.wait.side_effect = lambda *_: RoomDispatcher.on_command(node, SimpleNamespace(data='Стоп!'))
    with pytest.raises(MissionCanceled):
        RoomDispatcher.action_result(node, handle, 20)
    handle.cancel_goal_async.assert_called_once()
    assert node.active_goal is None


@pytest.mark.parametrize('end_x, expected', [(1.0, True), (1.4, False)])
def test_preflight_checks_path_endpoint(end_x, expected):
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import ComputePathToPose
    node = make_dispatcher()
    node.goal_pose.return_value = PoseStamped()
    end = PoseStamped()
    end.pose.position.x = end_x
    result = ComputePathToPose.Result()
    result.path.header.frame_id = 'map'
    result.path.poses = [end]
    node.action_result.return_value = SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED,
                                                      result=result)
    boundary = [[0, -1], [2, -1], [2, 1], [0, 1]]
    assert HardwareDispatcher.path_available(node, [1., 0., 0.], boundary) is expected
    assert not node.planner.send_goal_async.call_args.args[0].use_start


def test_progress_after_full_scan():
    from rclpy.serialization import serialize_message
    node = multi_dispatcher()
    node.show_progress = HardwareDispatcher.show_progress.__get__(node)
    node.inspect.return_value = Observation('absent')
    assert HardwareDispatcher.execute(node, TARGET).startswith('NOT_FOUND')
    markers = node.progress.publish.call_args.args[0]
    assert serialize_message(markers)
    assert node.navigate.call_count > 1
    assert all(m.color.g > m.color.r for m in markers.markers[2:])


def test_snapshot_flat_name_and_duplicate_timestamp(tmp_path):
    from datetime import datetime
    camera = Mock(directory=tmp_path)
    frame = CompressedImage()
    frame.header.stamp.sec = 1797100000
    timestamp = datetime.fromtimestamp(frame.header.stamp.sec).strftime('%Y-%m-%d_%H-%M-%S')
    name = f'красный_мяч_bedroom_{timestamp}'
    for suffix in ('', '_2'):
        path = RoomCamera.save(camera, frame, None, goal='../красный мяч', room='bedroom')
        assert path == tmp_path / (name + suffix) / 'image.jpg'
        assert (path.parent / 'pose.yaml').is_file()


def test_recheck_skipped_view_after_relocation():
    from room_navigation.viewpoints import View
    node = multi_dispatcher()
    node.path_available.side_effect = [False, True, True]
    node.inspect.return_value = Observation('absent')
    views = [View(x, 0., 0.) for x in range(3)]
    result = HardwareDispatcher.search_positions(node, TARGET, [0, 0, 0], views, ['pending']*3)
    assert result.startswith('NOT_FOUND')
    assert [call.args[1] for call in node.navigate.call_args_list] == [
        'arrival', 'view_3', 'view_2']


def test_rejected_detour_never_sent_to_navigation():
    from action_msgs.msg import GoalStatus
    from geometry_msgs.msg import PoseStamped
    from nav2_msgs.action import ComputePathToPose
    from room_navigation.viewpoints import View
    node = multi_dispatcher()
    node.path_available = HardwareDispatcher.path_available.__get__(node)
    node.goal_pose.return_value = PoseStamped()
    node.inspect.return_value = Observation('absent')
    result = ComputePathToPose.Result()
    result.path.header.frame_id = 'map'
    for x, y in [(1., 2.), (-.5, 2.), (3., 2.)]:
        pose = PoseStamped()
        pose.pose.position.x, pose.pose.position.y = x, y
        result.path.poses.append(pose)
    node.action_result.return_value = SimpleNamespace(status=GoalStatus.STATUS_SUCCEEDED,
                                                      result=result)
    views = [View(1., 2., 0.), View(3., 2., 0.)]
    summary = node.search_positions(TARGET, [1., 2., 0.], views, ['pending']*2)
    assert '№2 путь выходит за границы комнаты' in summary
    node.navigate.assert_called_once()
    assert not node.checked_path


def test_checked_route_only_visible_during_navigation():
    from room_navigation.viewpoints import View
    node = multi_dispatcher()
    views = [View(1., 2., 0.), View(3., 2., 0.)]
    node.checked_path = [(1., 2.), (3., 2.)]
    HardwareDispatcher.show_progress(node, 'bedroom', views, ['visited', 'active'])
    route = node.progress.publish.call_args.args[0].markers[-1]
    assert route.ns == 'checked_path'
    assert len(route.points) == 2
    node.checked_path = []
    HardwareDispatcher.show_progress(node, 'bedroom', views, ['visited', 'visited'])
    assert all(m.ns != 'checked_path' for m in node.progress.publish.call_args.args[0].markers)
