import itertools
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
from urdf_parser_py.urdf import URDF

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from sim_check import OFFSET, firmware_q  # noqa: E402
from sort_cubes import CLOSED, CUBE, DEG, HOLD_MIN, LIMITS, tcp_q  # noqa: E402

XACRO = Path(__file__).resolve().parents[1] / 'urdf' / 'arm.urdf.xacro'
TARGETS = [(0, 15, 5), (15, 0, 5), (-10, 10, -3), (10, 12, 0), (0, 18, 10)]


def rot(axis, q):
    a = np.asarray(axis, float)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(q) * k + (1 - math.cos(q)) * k @ k


def rpy_matrix(rpy):
    r, p, y = rpy
    return rot((0, 0, 1), y) @ rot((0, 1, 0), p) @ rot((1, 0, 0), r)


@pytest.fixture(scope='module')
def robot():
    xml = subprocess.run(['xacro', str(XACRO), 'use_meshes:=false'],
                         check=True, capture_output=True, text=True).stdout
    return URDF.from_xml_string(xml)


def fk(robot, q):
    root = robot.get_root()
    pose = {root: (np.eye(3), np.zeros(3))}
    todo = [root]
    while todo:
        parent = todo.pop()
        for joint_name, child in robot.child_map.get(parent, []):
            j = robot.joint_map[joint_name]
            r, p = pose[parent]
            xyz = np.array(j.origin.xyz if j.origin else (0, 0, 0))
            rj = rpy_matrix(j.origin.rpy) if j.origin and j.origin.rpy else np.eye(3)
            if j.type == 'revolute':
                rj = rj @ rot(j.axis, q.get(joint_name, 0.0))
            pose[child] = (r @ rj, p + r @ xyz)
            todo.append(child)
    return pose


def elevation(v, facing, normal):
    v = v - (v @ normal) * normal
    return math.degrees(math.atan2(v[2], v @ facing))


@pytest.mark.parametrize('target', TARGETS)
def test_firmware_ik_matches_urdf(robot, target):
    q = firmware_q(*target)
    servo = {name: q[name] / DEG + OFFSET[name] for name in OFFSET}
    theta2 = 225 - servo['elbow_joint']
    pose = fk(robot, q)

    shoulder = pose['upper_arm_link']
    elbow = pose['forearm_link']
    wrist = pose['gripper_base_link']
    psi = math.radians(servo['waist_joint'] - 90)
    facing = np.array([math.cos(psi), math.sin(psi), 0])
    normal = shoulder[0] @ np.array([0, -1.0, 0])

    assert abs(normal @ facing) < 1e-6
    assert elevation(elbow[1] - shoulder[1], facing, normal) == pytest.approx(servo['shoulder_joint'], abs=0.05)
    assert elevation(wrist[1] - elbow[1], facing, normal) == pytest.approx(
        servo['shoulder_joint'] + theta2 - 180, abs=0.05)

    gripper_dir = wrist[0] @ np.array([0, 0, 1.0])
    assert math.degrees(math.acos(min(1.0, -gripper_dir[2]))) < 0.5

    x, y, z = target
    want = shoulder[1] + np.array([y, -x, z]) / 100
    assert np.linalg.norm(wrist[1] - want) < 0.005


def polar(r, azimuth_deg, z):
    a = math.radians(azimuth_deg)
    return (r * math.cos(a), r * math.sin(a), z)


TCP_TARGETS = ([polar(r, a, z) for r, a in ((0.13, 10), (0.20, 12), (0.16, 35)) for z in (0.0125, 0.08)]
               + [polar(0.21, a, 0.08) for a in (-75, -50, -25)]
               + [polar(0.15, -85, 0.03), polar(0.15, 85, 0.03)])


@pytest.mark.parametrize('target', TCP_TARGETS)
def test_tcp_ik_matches_urdf(robot, target):
    pose = fk(robot, tcp_q(*target))
    assert np.linalg.norm(pose['tcp'][1] - np.array(target)) < 0.001
    gripper_dir = pose['gripper_base_link'][0] @ np.array([0, 0, 1.0])
    assert math.degrees(math.acos(min(1.0, -gripper_dir[2]))) < 0.5


def test_tcp_q_limits_match_urdf(robot):
    for joint, (lower, upper) in LIMITS.items():
        limit = robot.joint_map[joint].limit
        assert (lower * DEG, upper * DEG) == pytest.approx((limit.lower, limit.upper)), joint


@pytest.mark.parametrize('target', [(0.40, 0.0, 0.0), (-0.15, 0.0, 0.05), (0.03, 0.0, 0.0125)])
def test_tcp_ik_rejects_unreachable(target):
    with pytest.raises(ValueError):
        tcp_q(*target)


def jaw_boxes(robot, grip):
    q = {'gripper_joint': grip}
    q.update({j.name: (1.0 if j.mimic.multiplier is None else j.mimic.multiplier) * grip
              for j in robot.joints if j.mimic is not None and j.mimic.joint == 'gripper_joint'})
    pose = fk(robot, q)
    boxes = []
    for name in ('finger_left_jaw_link', 'finger_right_jaw_link'):
        r, p = pose[name]
        c = robot.link_map[name].collision
        half = np.array(c.geometry.size) / 2
        corners = [p + r @ (np.array(c.origin.xyz) + half * s) for s in itertools.product((-1, 1), repeat=3)]
        boxes.append((np.min(corners, 0), np.max(corners, 0)))
    return boxes


def test_hold_min_between_empty_and_held(robot):
    def gap(grip):
        (_, l_hi), (r_lo, _) = sorted(jaw_boxes(robot, grip), key=lambda b: b[0][1])
        return r_lo[1] - l_hi[1]

    lo, hi = 0.0, robot.joint_map['gripper_joint'].limit.upper
    while hi - lo > 1e-6:
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if gap(mid) < CUBE else (lo, mid)
    assert CLOSED < HOLD_MIN < lo
