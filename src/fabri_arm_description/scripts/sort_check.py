#!/usr/bin/env python3
import itertools
import math
import random
import subprocess
import sys
import time
import traceback

import numpy as np
import rclpy
from gz.msgs.pose_pb2 import Pose
from moveit_msgs.msg import RobotState
from moveit_msgs.srv import GetStateValidity
from sensor_msgs.msg import JointState

from sim_check import ARM, Checker
from sort_cubes import (BIN_HEIGHT, BIN_SIZE, BIN_WALL, CUBE, DEG, Sorter, bin_offset, box, camera_pose,
                        detect_cubes)

COLOURS = ['red', 'green', 'blue']
OUT_AZ = 20 * DEG
SCATTER_R = (0.12, 0.22)
SCATTER_AZ = (5 * DEG, 40 * DEG)
SPACING = 0.065
SEEN_TOL = 0.0015
OUT_OF_REACH = 0.30
SORT_TIMEOUT = 900
BIN_R = 0.21
BIN_SLOTS = [-75 * DEG, -50 * DEG, -25 * DEG]
TURNS = [0, 25, 45]


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def polar(r, azimuth):
    return r * math.cos(azimuth), r * math.sin(azimuth)


def move_bin(node, colour, azimuth):
    pose = Pose(name=f'{colour}_bin')
    pose.position.x, pose.position.y = polar(BIN_R, azimuth)
    pose.orientation.z, pose.orientation.w = math.sin(azimuth / 2), math.cos(azimuth / 2)
    return node.gz_call('set_pose', pose)


def place(node, colour, x, y, angle):
    pose = Pose(name=f'{colour}_cube')
    pose.position.x, pose.position.y, pose.position.z = x, y, CUBE / 2 + 0.001
    pose.orientation.z, pose.orientation.w = math.sin(angle / 2), math.cos(angle / 2)
    return node.gz_call('set_pose', pose)


def scatter(rng):
    while True:
        spots = [polar(rng.uniform(*SCATTER_R), rng.uniform(*SCATTER_AZ)) for _ in COLOURS]
        if all(math.dist(a, b) >= SPACING for a, b in itertools.combinations(spots, 2)):
            return spots


def run(node, seed):
    validity = node.create_client(GetStateValidity, 'check_state_validity')
    ready = node.gz_ready(timeout=60) and validity.wait_for_service(timeout_sec=60)
    if not ready:
        node.check('1 home is valid in MoveIt', False, 'Gazebo or move_group is not up')
        return
    for grip in (0.0, 0.44, 0.72):
        req = GetStateValidity.Request(group_name='arm', robot_state=RobotState(
            joint_state=JointState(name=ARM + ['gripper_joint'], position=[0.0] * len(ARM) + [grip])))
        res = node.wait(validity.call_async(req))
        node.check(f'1 home with the gripper at {grip:.2f} rad is valid in MoveIt', res.valid,
                   ', '.join(f'{c.contact_body_1}-{c.contact_body_2}' for c in res.contacts) or 'no contacts')

    rng = random.Random(seed)
    turns = TURNS[:]
    rng.shuffle(turns)
    spots = scatter(rng)
    ok = True
    for colour, (x, y), turn in zip(COLOURS, spots, turns):
        ok &= place(node, colour, x, y, math.atan2(y, x) + turn * DEG)
    node.sleep(1.0)
    flat = []
    for colour in COLOURS:
        _, p, up = node.entity(f'{colour}_cube')
        flat.append(abs(p[2] - CUBE / 2) < 0.001 and math.degrees(math.acos(min(1.0, abs(up[2])))) < 2)
    node.check('2 scatter the cubes', ok and all(flat), f'seed {seed}: ' + ', '.join(
        f'{c} at ({1000 * x:.0f}, {1000 * y:.0f}) mm turned {t}°' + ('' if f else ' NOT FLAT')
        for c, (x, y), t, f in zip(COLOURS, spots, turns, flat)))

    sorter = Sorter()
    view = sorter.look()
    cam = camera_pose(view, sorter.k, sorter.d)
    found = detect_cubes(view, cam)
    for colour in COLOURS:
        p = node.poses[f'{colour}_cube'].position
        errors = [(x - p.x, y - p.y) for c, x, y in found if c == colour]
        d = math.hypot(p.x - cam[3][0], p.y - cam[3][1])
        detail = f'{len(found)} cubes seen, {len(errors)} {colour}, {1000 * d:.0f} mm from the nadir'
        if len(errors) == 1:
            (ex, ey), = errors
            radial = (ex * (p.x - cam[3][0]) + ey * (p.y - cam[3][1])) / d
            detail += f', off by {1000 * math.hypot(ex, ey):.1f} mm ({1000 * radial:+.1f} mm along it)'
        node.check(f'2c camera finds the {colour} cube where it is', len(found) == 3 and len(errors) == 1
                   and math.hypot(*errors[0]) < SEEN_TOL, detail)

    slots = {c: BIN_SLOTS[(i + 1 + seed % 2) % 3] for i, c in enumerate(COLOURS)}
    ok = all([move_bin(node, c, a) for c, a in slots.items()])
    node.sleep(1.0)
    node.check('2b move the bins', ok, ', '.join(f'{c} at {a / DEG:.0f}°' for c, a in slots.items()))
    _, base0, _ = node.entity('fabri_arm')

    if not sorter.scene.wait_for_service(timeout_sec=30):
        raise RuntimeError('apply_planning_scene is not up')
    held = box('stale_held_cube', [((CUBE,) * 3, 0, 0, 0, 0)])
    held.header.frame_id = 'tcp'
    (sx, sy) = spots[0]
    sorter.apply(world=[held, box('stale_cube', [((CUBE,) * 3, sx, sy, CUBE / 2, math.atan2(sy, sx))])])
    sorter.apply(attach=['stale_held_cube'])
    sorter.destroy_node()
    start = time.time()
    try:
        code = subprocess.run(['ros2', 'run', 'fabri_arm_description', 'sort_cubes.py'],
                              timeout=SORT_TIMEOUT).returncode
    except subprocess.TimeoutExpired:
        code = 'timeout'
    node.check('3 sort_cubes.py finishes after a crashed run', code == 0,
               f'exit {code} after {time.time() - start:.0f} s')

    node.sleep(1.0)
    for colour in COLOURS:
        cube, b = node.poses.get(f'{colour}_cube'), node.poses.get(f'{colour}_bin')
        dx, dy = bin_offset(cube.position.x, cube.position.y, (b.position.x, b.position.y, yaw(b.orientation)))
        inside = max(abs(dx), abs(dy)) < BIN_SIZE / 2 - BIN_WALL and cube.position.z < BIN_HEIGHT
        node.check(f'4 {colour} cube in the {colour} bin', inside,
                   f'{1000 * dx:+.0f}, {1000 * dy:+.0f} mm from the bin centre, '
                   f'{1000 * cube.position.z:.0f} mm up')

    _, base1, _ = node.entity('fabri_arm')
    node.check('5 arm still fixed to the world', np.linalg.norm(base1 - base0) < 0.001,
               f'base moved {1000 * np.linalg.norm(base1 - base0):.2f} mm')

    ok = place(node, 'red', *polar(OUT_OF_REACH, OUT_AZ), OUT_AZ)
    for colour in ('green', 'blue'):
        b = node.poses[f'{colour}_bin']
        ok &= place(node, colour, b.position.x, b.position.y, yaw(b.orientation))
    node.sleep(1.0)
    run6 = subprocess.run(['ros2', 'run', 'fabri_arm_description', 'sort_cubes.py'],
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=300)
    print(run6.stdout, end='', flush=True)
    node.check('6 a cube out of reach fails sort_cubes.py',
               ok and run6.returncode == 1 and 'cannot reach the red cube' in run6.stdout,
               f'red at {100 * OUT_OF_REACH:.0f} cm, exit {run6.returncode}')


def main():
    seed = int(sys.argv[1]) if len(sys.argv) > 1 else random.randrange(10000)
    rclpy.init()
    node = Checker(world='sort', name='sort_check')
    try:
        run(node, seed)
    except Exception:
        traceback.print_exc()
        node.results.append(False)
    passed = sum(node.results)
    print(f'{passed}/{len(node.results)} checks passed', flush=True)
    node.destroy_node()
    rclpy.shutdown()
    sys.exit(0 if node.results and all(node.results) else 1)


if __name__ == '__main__':
    main()
