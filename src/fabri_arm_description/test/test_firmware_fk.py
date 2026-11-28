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
import real_arm  # noqa: E402
from real_arm import GRIP_CLOSED, GRIP_OPEN, JOINTS, TRIM, servo_line, servo_q  # noqa: E402
from real_arm import main as real_arm_main  # noqa: E402
from sort_cubes import CLOSED, CUBE, DEG, HOLD_MIN, LIMITS, OPEN, tcp_q  # noqa: E402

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


@pytest.fixture
def zero_trim(monkeypatch):
    for joint in TRIM:
        monkeypatch.setitem(TRIM, joint, 0.0)


HOME = {'waist_joint': 0.0, 'shoulder_joint': 0.0, 'elbow_joint': 0.0, 'wrist_roll_joint': 0.0,
        'wrist_pitch_joint': 0.0, 'gripper_joint': OPEN}


@pytest.mark.usefixtures('zero_trim')
def test_servo_line_at_home():
    assert servo_line(HOME) == f'900 900 450 900 900 {round(GRIP_OPEN * 10)}'


@pytest.mark.usefixtures('zero_trim')
def test_servo_line_follows_joint_angles():
    q = {**HOME, 'waist_joint': -30 * DEG, 'shoulder_joint': 10 * DEG, 'wrist_pitch_joint': 45.5 * DEG}
    assert servo_line(q).split()[:5] == ['600', '1000', '450', '900', '1355']


@pytest.mark.usefixtures('zero_trim')
def test_servo_line_closes_on_a_cube():
    assert servo_line({**HOME, 'gripper_joint': 0.445}).split()[5] == str(round(GRIP_CLOSED * 10))


@pytest.mark.usefixtures('zero_trim')
def test_servo_line_clamps_to_the_servo_range(monkeypatch):
    monkeypatch.setitem(TRIM, 'waist_joint', 100.0)
    assert servo_line({**HOME, 'elbow_joint': -60 * DEG}).split()[:3] == ['1800', '900', '0']


@pytest.mark.usefixtures('zero_trim')
def test_one_shot_line_for_a_tcp_point(monkeypatch, capsys):
    monkeypatch.setattr(sys, 'argv', ['real_arm.py', '128', '23', '80'])
    real_arm_main()
    assert capsys.readouterr().out == servo_line({**tcp_q(0.128, 0.023, 0.08), 'gripper_joint': OPEN}) + '\n'
    monkeypatch.setattr(sys, 'argv', ['real_arm.py', '128', '23', '12.5', 'closed'])
    real_arm_main()
    assert capsys.readouterr().out.split()[5] == str(round(GRIP_CLOSED * 10))


def test_one_shot_line_rejects_a_typo(monkeypatch, capsys):
    monkeypatch.setattr(sys, 'argv', ['real_arm.py', '128', '23', '80', 'close'])
    with pytest.raises(SystemExit):
        real_arm_main()
    assert capsys.readouterr().out == ''


@pytest.mark.usefixtures('zero_trim')
def test_report_gives_back_the_joint_angles(monkeypatch):
    monkeypatch.setitem(TRIM, 'shoulder_joint', 3.0)
    q = {**HOME, 'waist_joint': -30 * DEG, 'shoulder_joint': 10 * DEG, 'elbow_joint': 70 * DEG,
         'wrist_roll_joint': 5 * DEG, 'wrist_pitch_joint': 45.5 * DEG}
    got = servo_q(f'S {servo_line(q)}\n')
    for joint in JOINTS:
        assert got[joint] == pytest.approx(q[joint], abs=0.05 * DEG)


def test_report_maps_the_gripper_onto_its_stroke(monkeypatch):
    monkeypatch.setattr(real_arm, 'GRIP_CLOSED', 10.0)
    monkeypatch.setattr(real_arm, 'GRIP_OPEN', 70.0)
    grip = {s: servo_q(f'S 900 900 450 900 900 {s}')['gripper_joint'] for s in (0, 100, 400, 700, 900)}
    assert grip == pytest.approx({0: 0.0, 100: 0.0, 400: OPEN / 2, 700: OPEN, 900: OPEN})


@pytest.mark.parametrize('line', ['900 900 450 900 900 0', 'S 900 900 450 900 900', 'S 900 900 450 900 900 0 0',
                                  'S 900 900 450 900 900 1801', 'S 900 900 450 900 900 -1',
                                  'S 900 900 abc 900 900 0', 'Getting ready...', ''])
def test_report_rejects_anything_else(line):
    assert servo_q(line) is None
