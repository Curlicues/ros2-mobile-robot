"""Contracts shared by the hardware dispatcher and the simulated search."""
from unittest.mock import Mock

import pytest

from room_navigation.dispatcher import RoomDispatcher, load_rooms
from room_navigation.room_intent import interpret


def test_arrival_selected_by_name(tmp_path):
    catalog = tmp_path / 'rooms.yaml'
    catalog.write_text('bedroom:\n  aliases: [спальня, спальню]\n  viewpoints:\n'
                       '    window: [4, 1, 0]\n    arrival: [3, 2, -0.5]\n')
    node = Mock()
    node.rooms = load_rooms(catalog)
    node.navigate.return_value = None
    room, task = interpret('Поезжай в спальню', node.rooms, None, 'phrases', '', '')
    assert RoomDispatcher.visit_room(node, room, task) == 'ARRIVED bedroom/arrival'
    node.navigate.assert_called_once_with('bedroom', 'arrival', [3, 2, -0.5])


def test_simulation_search_requires_opt_in():
    rooms = {'kitchen': {'aliases': ['кухню']}}
    command = 'Поезжай на кухню и найди зелёный куб'
    with pytest.raises(ValueError):
        interpret(command, rooms, None, 'phrases', '', '')
    assert interpret(command, rooms, None, 'phrases', '', '', search=True) == ('kitchen', 'find_cube')


@pytest.mark.parametrize('point', ['window: [1, 2, 0]', 'arrival: [.nan, 2, 0]', 'arrival: [1, 2]'])
def test_invalid_hardware_arrival(tmp_path, point):
    catalog = tmp_path / 'rooms.yaml'
    catalog.write_text('bedroom:\n  aliases: [спальня]\n  viewpoints:\n    ' + point)
    with pytest.raises(ValueError):
        load_rooms(catalog)
