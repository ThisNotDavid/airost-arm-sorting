"""Check detect_cubes() in scripts/sort_cubes.py on synthetic overhead-camera images.

The camera matches worlds/sort.world: 640×480, horizontal FOV 1.0 rad, so f = 320 / tan(0.5)
= 586.4 px, looking straight down from 0.8 m. A 25 mm cube's top is 0.775 m away, about 19 px
across, and 100 px in the image is 100 × 0.775 / 586.4 = 0.132 m on the cube-top plane.
"""
import math
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from sort_cubes import CAMERA_XY, detect_cubes  # noqa: E402

F = 320 / math.tan(0.5)
K = [F, 0.0, 320.0, 0.0, F, 240.0, 0.0, 0.0, 1.0]
GROUND = (204, 204, 204)  # BGR, the grey ground plane
RED, GREEN, BLUE = (25, 40, 204), (25, 204, 25), (204, 25, 25)  # BGR, red's hue is about 3 of 180
RED_WRAPPED = (60, 20, 200)  # hue about 173 of 180, the other side of OpenCV's red wrap


def image(*squares):
    """Grey image with filled squares (u, v, side_px, bgr) centred at pixel (u, v)."""
    img = np.full((480, 640, 3), GROUND, np.uint8)
    for u, v, side, bgr in squares:
        h = side // 2
        cv2.rectangle(img, (u - h, v - h), (u + h, v + h), bgr, -1)
    return img


def cube(u, v, bgr):
    return (u, v, 19, bgr)


def test_finds_each_colour():
    found = detect_cubes(image(cube(200, 150, RED), cube(400, 300, GREEN), cube(500, 100, BLUE)), K)
    assert sorted(c for c, _, _ in found) == ['blue', 'green', 'red']


def test_red_on_both_sides_of_the_hue_wrap():
    found = detect_cubes(image(cube(200, 150, RED), cube(400, 300, RED_WRAPPED)), K)
    assert [c for c, _, _ in found] == ['red', 'red']


def test_cube_at_the_principal_point_is_under_the_camera():
    [(_, x, y)] = detect_cubes(image(cube(320, 240, GREEN)), K)
    assert (x, y) == pytest.approx(CAMERA_XY, abs=0.001)


def test_image_right_is_world_minus_y_and_image_up_is_world_plus_x():
    [(_, x, y)] = detect_cubes(image(cube(420, 240, BLUE)), K)
    assert (x - CAMERA_XY[0], y - CAMERA_XY[1]) == pytest.approx((0.0, -0.132), abs=0.002)
    [(_, x, y)] = detect_cubes(image(cube(320, 140, BLUE)), K)
    assert (x - CAMERA_XY[0], y - CAMERA_XY[1]) == pytest.approx((0.132, 0.0), abs=0.002)


def test_ignores_bins_sorted_cubes_and_large_blobs():
    img = image((200, 200, 46, RED), (200, 200, 40, GROUND),  # a red bin seen from above: walls only
                cube(200, 200, RED),                          # a red cube already in it
                (450, 300, 60, BLUE))                         # something big and blue (the arm)
    assert detect_cubes(img, K) == []


def test_blob_behind_the_waist_axis_is_the_arms_gripper():
    # At home the blue gripper is far above the base, so it projects behind it: v = 400 is x = -0.09 m
    assert detect_cubes(image(cube(320, 400, BLUE)), K) == []


def test_empty_image():
    assert detect_cubes(image(), K) == []
