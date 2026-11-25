"""Check the vision in scripts/sort_cubes.py on synthetic overhead-camera images.

The camera matches worlds/sort.world: 640×480, horizontal FOV 1.0 rad, so f = 320 / tan(0.5)
= 586.4 px, looking straight down from 0.8 m. A 25 mm cube's top is 0.775 m away, about 19 px
across, and its centre 0.7875 m, where 100 px in the image is 100 × 0.7875 / 586.4 = 0.134 m. A
second camera is tilted about 10° and moved, as a real webcam would be, so nothing may assume
straight down.
"""
import math
import sys
from pathlib import Path

import cv2
import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from sort_cubes import (ANCHOR_SIZE, ANCHORS, BIN_HEIGHT, BIN_MARKERS, BIN_SIZE, BIN_TAG_SIZE, CUBE,  # noqa: E402
                        MARKERS, TAG_OFFSET, bin_offset, blocked_bins, camera_pose, detect_bins, detect_cubes,
                        pixels, reach_mask, table_points, tag_corners)

F = 320 / math.tan(0.5)
K = [F, 0.0, 320.0, 0.0, F, 240.0, 0.0, 0.0, 1.0]
D = [0.0] * 5
CAMERA_XY, CAMERA_Z = (0.12, -0.07), 0.8  # the overhead camera in worlds/sort.world
GROUND = (204, 204, 204)  # BGR, the grey ground plane
RED, GREEN, BLUE = (25, 40, 204), (25, 204, 25), (204, 25, 25)  # BGR, red's hue is about 3 of 180
RED_WRAPPED = (60, 20, 200)  # hue about 173 of 180, the other side of OpenCV's red wrap
# Bin centres (x, y, yaw) unlike worlds/sort.world's, so hardcoded bin positions can't pass
BINS = {'red': (0.22, 0.12, 0.5), 'green': (0.02, -0.24, -1.4), 'blue': (0.30, -0.12, -2.6)}


def camera(c, target):
    """(K, D, R, c) of a camera at c looking at target, image up towards +x like the world's camera."""
    c = np.array(c, float)
    z = (np.array(target, float) - c) / np.linalg.norm(np.array(target, float) - c)
    x = np.cross(z, (1.0, 0.0, 0.0))
    x /= np.linalg.norm(x)
    return np.reshape(K, (3, 3)), np.array(D), np.array([x, np.cross(z, x), z]), c


STRAIGHT = camera((*CAMERA_XY, CAMERA_Z), (*CAMERA_XY, 0.0))
TILTED = camera((0.22, 0.01, 0.78), (0.12, -0.07, 0.0))
CAMERAS = pytest.mark.parametrize('cam', [STRAIGHT, TILTED], ids=['straight', 'tilted'])


def image(*squares):
    """Grey image with filled squares (u, v, side_px, bgr) centred at pixel (u, v)."""
    img = np.full((480, 640, 3), GROUND, np.uint8)
    for u, v, side, bgr in squares:
        h = side // 2
        cv2.rectangle(img, (u - h, v - h), (u + h, v + h), bgr, -1)
    return img


def cube(u, v, bgr):
    return (u, v, 19, bgr)


def solid_cube(img, cam, x, y, yaw, bgr):
    """Fill a cube's outline as cam sees it, top and near sides in one colour, as Gazebo renders it."""
    h, c, s = CUBE / 2, math.cos(yaw), math.sin(yaw)
    corners = [(x + c * u - s * v, y + s * u + c * v, z) for u in (-h, h) for v in (-h, h) for z in (0, CUBE)]
    hull = cv2.convexHull(np.round(pixels(cam, corners) * 16).astype(np.int32))
    cv2.fillConvexPoly(img, hull, bgr, shift=4)  # 4 fractional bits keep the corners sub-pixel
    return img


def paste_tag(img, cam, marker_id, x, y, yaw, side):
    """Draw a flat tag on the table as cam sees it: the marker, side m across, in a one-cell white margin."""
    px, pad = 30, 5  # 6 cells of 5 px, close to its size in the image, so the warp hardly aliases
    tex = cv2.copyMakeBorder(cv2.aruco.generateImageMarker(MARKERS, marker_id, px), pad, pad, pad, pad,
                             cv2.BORDER_CONSTANT, value=255)
    n = px + 2 * pad
    edges = np.float32([(0, 0), (n, 0), (n, n), (0, n)]) - 0.5  # pixel centres are at integers
    h = cv2.getPerspectiveTransform(edges, pixels(cam, tag_corners(x, y, yaw, side * n / px)).astype(np.float32))
    size = img.shape[1::-1]
    mask = cv2.warpPerspective(np.full((n, n), 255, np.uint8), h, size) > 0
    img[mask] = cv2.warpPerspective(cv2.cvtColor(tex, cv2.COLOR_GRAY2BGR), h, size)[mask]


def tags_image(cam, bins, anchors=ANCHORS):
    """Grey table with the anchor tags and the tags of bins {colour: (x, y, yaw) of its centre}."""
    img = image()
    for i in anchors:
        paste_tag(img, cam, i, *ANCHORS[i], ANCHOR_SIZE)
    ids = {colour: i for i, colour in BIN_MARKERS.items()}
    for colour, (x, y, yaw) in bins.items():
        paste_tag(img, cam, ids[colour], x + TAG_OFFSET * math.cos(yaw), y + TAG_OFFSET * math.sin(yaw), yaw,
                  BIN_TAG_SIZE)
    return img


@CAMERAS
def test_camera_pose_maps_the_table(cam):
    # Checked on the table, not as the camera's centre: seen nearly face-on, a tilt and a sideways
    # shift of the camera trade off (0.3° for 4 mm), and that changes no point on the table.
    est = camera_pose(tags_image(cam, {}), K, D)
    grid = np.array([(x, y, CUBE) for x in np.linspace(0.05, 0.3, 6) for y in np.linspace(-0.3, 0.2, 6)])
    assert table_points(est, pixels(cam, grid), CUBE) == pytest.approx(grid[:, :2], abs=0.002)


def test_camera_pose_needs_both_anchors():
    with pytest.raises(RuntimeError, match='anchor'):
        camera_pose(tags_image(STRAIGHT, {}, anchors=list(ANCHORS)[:1]), K, D)


@CAMERAS
def test_finds_bins_where_they_are(cam):
    img = tags_image(cam, BINS)
    found = detect_bins(img, camera_pose(img, K, D))
    assert found.keys() == BINS.keys()
    for colour, (x, y, yaw) in BINS.items():
        fx, fy, fyaw = found[colour]
        assert (fx, fy) == pytest.approx((x, y), abs=0.002), colour
        assert math.degrees(abs(math.remainder(fyaw - yaw, math.tau))) < 1, colour


def test_a_bin_without_its_tag_is_not_found():
    two = {c: BINS[c] for c in ('red', 'blue')}
    img = tags_image(STRAIGHT, two)
    assert detect_bins(img, camera_pose(img, K, D)).keys() == two.keys()


def test_bin_offset_is_in_the_bins_frame():
    # A bin turned 90° has its x along world +y
    assert bin_offset(0.10, 0.22, (0.10, 0.20, math.pi / 2)) == pytest.approx((0.02, 0.0))
    assert bin_offset(0.09, 0.20, (0.10, 0.20, math.pi / 2)) == pytest.approx((0.0, 0.01))


def test_a_bin_holding_a_cube_of_another_colour_is_blocked():
    # A drop there would bury that cube out of the camera's sight
    bx, by, a = BINS['blue']

    def at(colour, d):  # a cube d m from the blue bin's centre along the bin's x
        return colour, bx + d * math.cos(a), by + d * math.sin(a)

    blue, red = ('blue', 0.15, 0.05), ('red', 0.12, 0.10)  # waiting on the table
    assert blocked_bins([blue], [blue, at('red', 0.01)], BINS) == {'blue'}
    assert blocked_bins([blue], [blue, at('red', (BIN_SIZE + CUBE) / 2)], BINS) == set()  # touching outside
    assert blocked_bins([red], [red, at('red', 0.01)], BINS) == set()  # only the bin of a waiting colour


def test_tags_are_not_cubes():
    assert detect_cubes(tags_image(STRAIGHT, BINS), STRAIGHT) == []


@CAMERAS
@pytest.mark.parametrize('turn', [0, 45])
def test_cubes_away_from_the_nadir_are_found_at_their_centres(cam, turn):
    # Away from the point under the camera it sees the near side faces too. A cube is centrally
    # symmetric, so its outline's centroid is the image of its centre, half a cube up.
    spots = {'red': (0.17, 0.14), 'green': (0.22, 0.02), 'blue': (0.10, 0.10)}
    img = image()
    for (colour, (x, y)), bgr in zip(spots.items(), (RED, GREEN, BLUE)):
        solid_cube(img, cam, x, y, math.atan2(y, x) + math.radians(turn), bgr)
    found = detect_cubes(img, cam)
    assert sorted(c for c, _, _ in found) == sorted(spots)
    for colour, x, y in found:
        assert (x, y) == pytest.approx(spots[colour], abs=0.001), colour


def test_solid_cube_under_the_camera():
    # The control for the test above: straight under the camera no side shows, so the drawing has no bias
    [(_, x, y)] = detect_cubes(solid_cube(image(), STRAIGHT, *CAMERA_XY, 0.3, GREEN), STRAIGHT)
    assert (x, y) == pytest.approx(CAMERA_XY, abs=0.0003)


def test_finds_each_colour():
    found = detect_cubes(image(cube(200, 150, RED), cube(400, 300, GREEN), cube(500, 100, BLUE)), STRAIGHT)
    assert sorted(c for c, _, _ in found) == ['blue', 'green', 'red']


def test_red_on_both_sides_of_the_hue_wrap():
    found = detect_cubes(image(cube(200, 150, RED), cube(400, 300, RED_WRAPPED)), STRAIGHT)
    assert [c for c, _, _ in found] == ['red', 'red']


def test_cube_at_the_principal_point_is_under_the_camera():
    [(_, x, y)] = detect_cubes(image(cube(320, 240, GREEN)), STRAIGHT)
    assert (x, y) == pytest.approx(CAMERA_XY, abs=0.001)


def test_image_right_is_world_minus_y_and_image_up_is_world_plus_x():
    step = 100 * (CAMERA_Z - CUBE / 2) / F  # m for 100 px, at a cube's centre height
    [(_, x, y)] = detect_cubes(image(cube(420, 240, BLUE)), STRAIGHT)
    assert (x - CAMERA_XY[0], y - CAMERA_XY[1]) == pytest.approx((0.0, -step), abs=0.001)
    [(_, x, y)] = detect_cubes(image(cube(320, 140, BLUE)), STRAIGHT)
    assert (x - CAMERA_XY[0], y - CAMERA_XY[1]) == pytest.approx((step, 0.0), abs=0.001)


def test_ignores_bins_sorted_cubes_and_large_blobs():
    img = image((200, 200, 46, RED), (200, 200, 40, GROUND),  # a red bin seen from above: walls only
                cube(200, 200, RED),                          # a red cube already in it
                (450, 300, 60, BLUE))                         # something big and blue (the arm)
    assert detect_cubes(img, STRAIGHT) == []


def test_blob_behind_the_waist_axis_is_the_arms_gripper():
    # At home the blue gripper is far above the base, so it projects behind it: v = 400 is x = -0.09 m
    assert detect_cubes(image(cube(320, 400, BLUE)), STRAIGHT) == []


def test_a_red_blob_behind_the_waist_axis_is_a_cube():
    # Only the gripper is blue, so a red cube knocked behind the base must be reported, not dropped
    [(colour, x, _)] = detect_cubes(image(cube(320, 400, RED)), STRAIGHT)
    assert colour == 'red' and x < 0


def test_a_cube_touching_its_bin_is_found():
    # The 46 px square is a 60 mm bin's wall tops (0.77 m from the camera), so its pose is known
    [(bx, by)] = table_points(STRAIGHT, [(200, 200)], BIN_HEIGHT)

    def walls(bgr):
        return (200, 200, 46, bgr), (200, 200, 40, GROUND)

    red_bin = {'red': (bx, by, 0.0)}
    [(colour, x, y)] = detect_cubes(image(*walls(RED), cube(232, 200, RED)), STRAIGHT, red_bin)
    assert colour == 'red'
    # The blanked walls include their near face, which hides the strip of the cube in front of it
    assert (x, y) == pytest.approx(tuple(table_points(STRAIGHT, [(232, 200)], CUBE / 2)[0]), abs=0.005)
    assert detect_cubes(image(*walls(RED), cube(200, 200, RED)), STRAIGHT, red_bin) == []  # sorted
    # A bin is blanked in its own colour only, so a cube in the wrong bin stays in view
    [(colour, _, _)] = detect_cubes(image(*walls(BLUE), cube(200, 200, RED)), STRAIGHT, {'blue': (bx, by, 0.0)})
    assert colour == 'red'


def test_reach_mask_matches_tcp_q():
    reach = reach_mask(STRAIGHT, (480, 640))
    for (x, y), reachable in (((0.15, 0.05), True),    # in front of the arm
                              ((0.30, 0.0), False),    # past the 0.256 m reach
                              ((-0.05, 0.02), False)):  # behind the waist, past its ±90° limit
        [(u, v)] = pixels(STRAIGHT, [(x, y, CUBE / 2)])
        assert reach[round(v), round(u)] == reachable, (x, y)


def test_empty_image():
    assert detect_cubes(image(), STRAIGHT) == []
