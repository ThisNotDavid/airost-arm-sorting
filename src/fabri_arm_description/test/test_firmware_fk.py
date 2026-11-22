"""Check the URDF against the firmware IK, moveToPos() in my-first-robotic-arm codes/servo.c.

For each target, the firmware's servo angles go through q = servo - offset into the URDF's
forward kinematics. The link directions must match the firmware's triangle exactly.

Positions are measured from the shoulder shaft, which in the CAD sits 13.9 mm in front of the
waist axis. The firmware assumes it is on the waist axis, so the real arm lands about 16 mm
from where the firmware aims. From the shoulder shaft the wrist is 4.3 mm off, because the
forearm is 122.3 mm (not 120) and the wrist sits 3.7 mm to one side of the arm plane.
"""
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
from urdf_parser_py.urdf import URDF

XACRO = Path(__file__).resolve().parents[1] / 'urdf' / 'arm.urdf.xacro'
ARM = FORE = 12.0  # cm, servo.c
OFFSET = {'waist_joint': 90, 'shoulder_joint': 90, 'elbow_joint': 45, 'wrist_pitch_joint': 90}
TARGETS = [(0, 15, 5), (15, 0, 5), (-10, 10, -3), (10, 12, 0), (0, 18, 10)]  # cm, all within 0..180°


def firmware_ik(x, y, z):
    h = math.hypot(x, y)
    b = math.degrees(math.atan2(y, x))
    l = math.hypot(z, h)
    phi = math.degrees(math.atan2(z, h))
    theta1 = math.degrees(math.acos((FORE**2 + l * l - ARM**2) / (2 * FORE * l)))
    theta2 = math.degrees(math.acos((FORE**2 + ARM**2 - l * l) / (2 * FORE * ARM)))
    servo = {'waist_joint': b, 'shoulder_joint': theta1 + phi,
             'elbow_joint': 225 - theta2, 'wrist_pitch_joint': 180 - theta1 - theta2 - phi}
    assert all(0 <= s <= 180 for s in servo.values()), servo
    return servo, theta2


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
    """World rotation and position of every link."""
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
    servo, theta2 = firmware_ik(*target)
    q = {name: math.radians(servo[name] - OFFSET[name]) for name in OFFSET}
    pose = fk(robot, q)

    shoulder = pose['upper_arm_link']
    elbow = pose['forearm_link']
    wrist = pose['gripper_base_link']
    # Firmware +y is URDF +X (servo 90° faces forward), so the arm faces b - 90°
    psi = math.radians(servo['waist_joint'] - 90)
    facing = np.array([math.cos(psi), math.sin(psi), 0])
    normal = shoulder[0] @ np.array([0, -1.0, 0])   # shoulder axis, normal to the arm plane

    assert abs(normal @ facing) < 1e-6
    assert elevation(elbow[1] - shoulder[1], facing, normal) == pytest.approx(servo['shoulder_joint'], abs=0.05)
    assert elevation(wrist[1] - elbow[1], facing, normal) == pytest.approx(
        servo['shoulder_joint'] + theta2 - 180, abs=0.05)

    # Gripper straight down
    gripper_dir = wrist[0] @ np.array([0, 0, 1.0])
    assert math.degrees(math.acos(-gripper_dir[2])) < 0.5

    # Wrist position from the shoulder shaft (4.3 mm of known CAD offsets, see the docstring)
    x, y, z = target
    want = shoulder[1] + np.array([y, -x, z]) / 100
    assert np.linalg.norm(wrist[1] - want) < 0.005


# ---- tcp_q: IK on the real CAD geometry, used by scripts/sort_cubes.py ----

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))


def polar(r, azimuth_deg, z):
    a = math.radians(azimuth_deg)
    return (r * math.cos(a), r * math.sin(a), z)


# The sort world's layout: cube grasps and the points above them on the loading lane, then the
# release points above the bins, plus a low point far to each side
TCP_TARGETS = ([polar(r, 20, z) for r in (0.12, 0.155, 0.19) for z in (0.0125, 0.08)]
               + [polar(0.21, a, 0.08) for a in (-75, -50, -25)]
               + [polar(0.15, -85, 0.03), polar(0.15, 85, 0.03)])


@pytest.mark.parametrize('target', TCP_TARGETS)
def test_tcp_ik_matches_urdf(robot, target):
    from sort_cubes import tcp_q
    pose = fk(robot, tcp_q(*target))
    assert np.linalg.norm(pose['tcp'][1] - np.array(target)) < 0.001
    gripper_dir = pose['gripper_base_link'][0] @ np.array([0, 0, 1.0])
    assert math.degrees(math.acos(-gripper_dir[2])) < 0.5


@pytest.mark.parametrize('target', [(0.40, 0.0, 0.0), (-0.15, 0.0, 0.05), (0.03, 0.0, 0.0125)])
def test_tcp_ik_rejects_unreachable(target):
    from sort_cubes import tcp_q
    with pytest.raises(ValueError):
        tcp_q(*target)
