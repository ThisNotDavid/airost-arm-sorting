#!/usr/bin/env python3
"""End-to-end check of the sorting, with the sort world and move_group already running.

    ros2 launch fabri_arm_description sim.launch.py world:=sort    # add gui:=false to run headless
    ros2 launch fabri_arm_moveit_config move_group.launch.py       # add rviz:=false to run headless
    ros2 run fabri_arm_description sort_check.py [seed]

Puts the cubes on the loading lane in a random order, turned 0°, 25° and 45° from square, moves the
bins round so their colours are in a different order from the world's, leaves in MoveIt what a
crashed run would, runs sort_cubes.py, then checks with Gazebo's ground truth that every cube is in
the bin of its colour. Last, it leaves one cube out of reach and checks that sort_cubes.py fails.
Each check prints PASS or FAIL with its numbers. The exit code is 1 if any check fails.
"""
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

from sim_check import ARM, CUBE, DEG, Checker
from sort_cubes import BIN_HEIGHT, BIN_SIZE, BIN_WALL, Sorter, box

COLOURS = ['red', 'green', 'blue']
LANE = 20 * DEG                 # loading lane azimuth, as in worlds/sort.world
SLOTS = [0.12, 0.155, 0.19]     # m from the waist axis
OUT_OF_REACH = 0.30             # m from the waist axis, past the 0.256 m grasp reach, still in view
SORT_TIMEOUT = 900              # s of wall time for sort_cubes.py
BIN_R = 0.21                    # m, the bins' distance from the waist axis in worlds/sort.world
BIN_SLOTS = [-75 * DEG, -50 * DEG, -25 * DEG]  # the bins' azimuths there, red, green, blue, each facing the arm
TURNS = [0, 25, 45]             # degrees each cube is turned from facing the arm: square, part turned, worst case


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def xyz(pose):
    return np.array([pose.position.x, pose.position.y, pose.position.z])


def polar(r, azimuth):
    return r * math.cos(azimuth), r * math.sin(azimuth)


def move_bin(node, colour, azimuth):
    """Put a bin BIN_R out at azimuth, facing the arm. True if Gazebo moved it."""
    pose = Pose(name=f'{colour}_bin')
    pose.position.x, pose.position.y = polar(BIN_R, azimuth)
    pose.orientation.z, pose.orientation.w = math.sin(azimuth / 2), math.cos(azimuth / 2)
    return node.gz_call('set_pose', pose)


def place(node, colour, x, y, angle):
    """Put a cube on the ground at (x, y), turned by angle about vertical. True if Gazebo moved it."""
    pose = Pose(name=f'{colour}_cube')
    pose.position.x, pose.position.y, pose.position.z = x, y, CUBE / 2 + 0.001
    pose.orientation.z, pose.orientation.w = math.sin(angle / 2), math.cos(angle / 2)
    return node.gz_call('set_pose', pose)


def run(node, seed):
    # 1. MoveIt sees home as collision-free at any gripper opening, so the SRDF's disabled pairs are complete
    validity = node.create_client(GetStateValidity, 'check_state_validity')
    ready = node.gz_ready(timeout=60) and validity.wait_for_service(timeout_sec=60)
    if not ready:
        node.check('1 home is valid in MoveIt', False, 'Gazebo or move_group is not up')
        return
    for grip in (0.0, 0.44, 0.72):  # closed, holding a cube, open
        req = GetStateValidity.Request(group_name='arm', robot_state=RobotState(
            joint_state=JointState(name=ARM + ['gripper_joint'], position=[0.0] * len(ARM) + [grip])))
        res = node.wait(validity.call_async(req))
        node.check(f'1 home with the gripper at {grip:.2f} rad is valid in MoveIt', res.valid,
                   ', '.join(f'{c.contact_body_1}-{c.contact_body_2}' for c in res.contacts) or 'no contacts')

    # 2. Cubes on the lane in a random order, turned by random ones of TURNS: the 5-axis arm can't turn
    # its gripper to match, and a 45° cube is 35.4 mm across, against the jaws' 37.1 mm open
    rng = random.Random(seed)
    order, turns = COLOURS[:], TURNS[:]
    rng.shuffle(order)
    rng.shuffle(turns)
    ok = True
    for colour, r, turn in zip(order, SLOTS, turns):
        ok &= place(node, colour, *polar(r, LANE), LANE + turn * DEG)
    node.sleep(1.0)
    node.check('2 shuffle the cubes', ok, f'seed {seed}: ' + ', '.join(
        f'{c} at {100 * r:.1f} cm turned {t}°' for c, r, t in zip(order, SLOTS, turns)))

    # 2b. Turn the bins' colours round their slots, never back to the world's order: check 4 then
    # passes only if sort_cubes.py found the bins by their tags
    slots = {c: BIN_SLOTS[(i + 1 + seed % 2) % 3] for i, c in enumerate(COLOURS)}
    ok = all([move_bin(node, c, a) for c, a in slots.items()])
    node.sleep(1.0)
    node.check('2b move the bins', ok, ', '.join(f'{c} at {a / DEG:.0f}°' for c, a in slots.items()))
    _, base0, _ = node.entity('fabri_arm')

    # 3. Sort, starting from what a sort_cubes.py run that died mid-carry leaves in move_group:
    # its held cube still on the gripper, and a cube it saw on the lane
    sorter = Sorter()
    if not sorter.scene.wait_for_service(timeout_sec=30):
        raise RuntimeError('apply_planning_scene is not up')
    held = box('stale_held_cube', [((CUBE,) * 3, 0, 0, 0, 0)])
    held.header.frame_id = 'tcp'  # MoveIt puts it at the gripper
    sorter.apply(world=[held, box('stale_lane_cube', [((CUBE,) * 3, *polar(SLOTS[0], LANE), CUBE / 2, LANE)])])
    sorter.apply(attach=['stale_held_cube'])
    sorter.destroy_node()  # before sort_cubes.py starts a node of the same name
    start = time.time()
    try:
        code = subprocess.run(['ros2', 'run', 'fabri_arm_description', 'sort_cubes.py'],
                              timeout=SORT_TIMEOUT).returncode
    except subprocess.TimeoutExpired:
        code = 'timeout'
    node.check('3 sort_cubes.py finishes after a crashed run', code == 0,
               f'exit {code} after {time.time() - start:.0f} s')

    # 4. Every cube inside the walls of its own bin
    node.sleep(1.0)
    for colour in COLOURS:
        cube, bin_pose = node.poses.get(f'{colour}_cube'), node.poses.get(f'{colour}_bin')
        d = xyz(cube) - xyz(bin_pose)
        a = -yaw(bin_pose.orientation)
        dx, dy = d[0] * math.cos(a) - d[1] * math.sin(a), d[0] * math.sin(a) + d[1] * math.cos(a)
        inside = max(abs(dx), abs(dy)) < BIN_SIZE / 2 - BIN_WALL and cube.position.z < BIN_HEIGHT
        node.check(f'4 {colour} cube in the {colour} bin', inside,
                   f'{1000 * dx:+.0f}, {1000 * dy:+.0f} mm from the bin centre, '
                   f'{1000 * cube.position.z:.0f} mm up')

    _, base1, _ = node.entity('fabri_arm')
    node.check('5 arm still fixed to the world', np.linalg.norm(base1 - base0) < 0.001,
               f'base moved {1000 * np.linalg.norm(base1 - base0):.2f} mm')

    # 6. Only a cube out of reach is left: sort_cubes.py must fail, not report nothing left to sort
    ok = place(node, 'red', *polar(OUT_OF_REACH, LANE), LANE)
    for colour in ('green', 'blue'):  # into their bins, whatever check 3 did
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
