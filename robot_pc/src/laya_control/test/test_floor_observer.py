"""Check the overlay decision for synthetic floor scenes."""
from laya_control.floor_observer import locate
import numpy as np


def test_floor_and_object_contact():
    image = np.full((240, 320, 3), 165, np.uint8)
    assert not locate(image)[1]
    image[110:175, 130:190] = 30
    _, contacts = locate(image)
    assert len(contacts) == 1 and contacts[0][0]
    assert 170 <= contacts[0][1][1] <= 177
    image[:] = 165
    image[110:132, :45] = 30
    _, contacts = locate(image)
    assert len(contacts) == 1 and not contacts[0][0]
    image[:] = 165
    image[150:185, :45] = 30
    _, contacts = locate(image)
    assert len(contacts) == 1 and contacts[0][0]


def test_right_box_shadow_crosses_corridor():
    image = np.full((240, 320, 3), 165, np.uint8)
    image[90:144, 285:] = 20
    image[144:174, 285:] = 100
    _, contacts = locate(image)
    assert len(contacts) == 1
    hit, point, _ = contacts[0]
    assert not hit and abs(point[1] - 144) <= 2
    image[144:174, 285:] = 20
    _, contacts = locate(image)
    assert len(contacts) == 1 and contacts[0][0]


def test_gray_obstacle_without_shadow_edge_is_kept():
    image = np.full((240, 320, 3), 165, np.uint8)
    image[135:180, 130:190] = 100
    _, contacts = locate(image)
    assert len(contacts) == 1 and contacts[0][0]


def test_smooth_floor_reflection_has_no_contact():
    y, x = np.indices((240, 320))
    light = 135 + 75*np.exp(-((x-170)/36)**2 - ((y-121)/24)**2)
    image = np.repeat(light.astype(np.uint8)[:, :, None], 3, axis=2)
    assert not locate(image)[1]


def test_floor_seam_in_cast_shadow_does_not_create_second_object():
    image = np.full((240, 320, 3), 165, np.uint8)
    image[90:144, 285:] = 20
    image[144:174, 285:] = 100
    image[153:156, 285:] = 210
    _, contacts = locate(image)
    assert len(contacts) == 1 and not contacts[0][0]
