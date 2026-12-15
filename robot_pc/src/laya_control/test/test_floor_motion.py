"""Verify image motion evidence with known synthetic translations."""
import cv2
from laya_control.floor_motion_check import evaluate
import numpy as np


def test_known_translation():
    image = np.random.default_rng(42).integers(256, size=(240, 320), dtype=np.uint8)
    contour = np.int32([[[60, 60]], [[200, 60]], [[200, 160]], [[60, 160]]])
    warp = np.float64([[1, 0, 6], [0, 1, 0], [0, 0, 1]])
    previous = cv2.warpPerspective(image, warp, (320, 240))
    assert evaluate(image, previous, warp, contour) == 'consistent'
    assert evaluate(image, image, warp, contour) == 'inconsistent'
    flat = np.zeros_like(image)
    assert evaluate(flat, flat, warp, contour) == 'unknown_texture'
