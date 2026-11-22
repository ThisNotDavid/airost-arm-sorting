#!/usr/bin/env python3
"""Sort the red, green and blue cubes into the bins of the same colour.

    ros2 launch fabri_arm_description sim.launch.py world:=sort
    ros2 launch fabri_arm_moveit_config move_group.launch.py
    ros2 run fabri_arm_description sort_cubes.py

The overhead camera finds each cube and its colour, and the colour alone picks the bin. MoveIt
plans every move around the ground, the bins and the cubes, with the held cube attached to the
gripper. The node owns move_group's planning scene and clears it first. Exits 0 once the camera
sees no cube left to sort, and 1 if a cube is out of reach or cubes are left after MAX_CYCLES.
"""
import math
import sys
import time

import cv2
import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from cv_bridge import CvBridge
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (AttachedCollisionObject, CollisionObject, Constraints, JointConstraint,
                             MoveItErrorCodes, PlanningScene)
from moveit_msgs.srv import ApplyPlanningScene
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from sensor_msgs.msg import CameraInfo, Image
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectoryPoint

CUBE = 0.025  # m, side
# Bins in worlds/sort.world: open-topped, 60 mm square, 3 mm walls, facing the arm
BIN_AZIMUTH = {'red': -75, 'green': -50, 'blue': -25}  # deg
BIN_R, BIN_SIZE, BIN_WALL, BIN_HEIGHT = 0.21, 0.06, 0.003, 0.03
ABOVE = 0.08            # m, tcp height for travel: a held cube clears the bin walls
OPEN, CLOSED = 0.72, 0.0  # gripper_joint, rad
GRIPPER_LINKS = ['gripper_base_link', 'tcp', 'finger_left_link', 'finger_right_link',
                 'finger_left_rocker_link', 'finger_right_rocker_link',
                 'finger_left_jaw_link', 'finger_right_jaw_link']
MAX_CYCLES = 6          # a failed pick is retried on the next cycle, but not forever
# MoveIt speed scaling. Carrying is slower: a fast swing makes the mimic finger's stiff
# velocity servo chatter against the cube, which walks it along the jaws (11 mm at 1.5 s per
# lane-to-bin swing, under 0.5 mm at 4 s, the speed of 0.1).
SPEED, CARRY_SPEED = 0.3, 0.1
# Overhead camera in worlds/sort.world: straight down, image up is +x and image right is -y
CAMERA_XY = (0.12, -0.07)
CAMERA_Z = 0.8
# OpenCV hue bands (0-180). Red wraps round 0.
HUES = {'red': [(0, 10), (170, 180)], 'green': [(45, 75)], 'blue': [(105, 135)]}

# Real CAD geometry from arm.urdf.xacro (m). The firmware IK assumes a = 0, L2 = L1 and s = 0,
# which puts the gripper about 16 mm off target.
A = 0.013919             # shoulder shaft in front of the waist axis
Z_S = 0.05725 + 0.070276  # shoulder shaft height
L1 = 0.119999            # upper arm, shoulder to elbow
L2 = 0.08975 + 0.0325    # forearm, elbow to wrist centre
D = 0.1201               # wrist centre to tcp
S = -0.000009 + 0.0105 - 0.014201 + 0.0082  # tcp to the side of the arm plane, along the shoulder axis
DEG = math.pi / 180
LIMITS = {'waist_joint': (-90, 90), 'shoulder_joint': (-90, 90), 'elbow_joint': (-45, 135),
          'wrist_roll_joint': (-90, 90), 'wrist_pitch_joint': (-90, 90)}


def tcp_q(x, y, z):
    """Joint angles (rad) that put the tcp at (x, y, z) in base_link with the gripper pointing down.

    The firmware's triangle (moveToPos() in my-first-robotic-arm codes/servo.c) on the real
    geometry. Raises ValueError if the target is out of reach or past a joint limit.
    """
    rho = math.hypot(x, y)
    if rho <= abs(S):
        raise ValueError(f'({x}, {y}, {z}) is on the waist axis')
    r = math.sqrt(rho * rho - S * S) - A
    h = z + D - Z_S
    l = math.hypot(r, h)
    c1 = (L1 * L1 + l * l - L2 * L2) / (2 * L1 * l)
    c2 = (L1 * L1 + L2 * L2 - l * l) / (2 * L1 * L2)
    if not (-1 <= c1 <= 1 and -1 <= c2 <= 1):
        raise ValueError(f'({x}, {y}, {z}) is out of reach')
    phi = math.atan2(h, r)
    t1, t2 = math.acos(c1), math.acos(c2)
    q = {'waist_joint': math.atan2(y, x) - math.asin(S / rho),
         'shoulder_joint': t1 + phi - 90 * DEG,
         'elbow_joint': 180 * DEG - t2,
         'wrist_roll_joint': 0.0,
         'wrist_pitch_joint': 90 * DEG - t1 - t2 - phi}
    for joint, (lower, upper) in LIMITS.items():
        if not lower * DEG <= q[joint] <= upper * DEG:
            raise ValueError(f'({x}, {y}, {z}) needs {joint} at {q[joint] / DEG:.0f}°')
    return q


def detect_cubes(bgr, k):
    """Cubes the overhead camera sees, as (colour, x, y) of each centre in base_link (m).

    k is CameraInfo.k. Only blobs about the size of a cube's top face count: bins are bigger, and a
    cube already in its bin lies inside the bin's outline. The arm's blue gripper, seen from above
    at home, can pass too. Being much closer to the camera, it maps to a point behind the waist
    axis (about x = -0.1 m), where no cube or bin is, so blobs there are dropped.
    """
    fx, cx, fy, cy = k[0], k[2], k[4], k[5]
    depth = CAMERA_Z - CUBE                     # to the cube tops
    area = (CUBE * fx / depth) ** 2             # px, a cube's top face
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    found = []
    for colour, bands in HUES.items():
        mask = np.zeros(hsv.shape[:2], np.uint8)
        for lo, hi in bands:
            mask |= cv2.inRange(hsv, (lo, 100, 50), (hi, 255, 255))
        for contour in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
            m = cv2.moments(contour)
            if 0.5 * area <= m['m00'] <= 2 * area:
                u, v = m['m10'] / m['m00'], m['m01'] / m['m00']
                x, y = CAMERA_XY[0] - (v - cy) * depth / fy, CAMERA_XY[1] - (u - cx) * depth / fx
                # shortcut: anything behind the waist axis is taken to be the arm's own gripper, so a cube
                # knocked behind the base goes unreported. Mask the gripper's spot in the home image to upgrade.
                if x > 0:
                    found.append((colour, x, y))
    return found


def polar(r, azimuth):
    return r * math.cos(azimuth), r * math.sin(azimuth)


def box(name, primitives):
    """A collision object in the world frame from (size xyz, x, y, z, yaw) boxes."""
    obj = CollisionObject(id=name, operation=CollisionObject.ADD)
    obj.header.frame_id = 'world'
    for size, x, y, z, yaw in primitives:
        obj.primitives.append(SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size)))
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = float(x), float(y), float(z)
        pose.orientation.z, pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        obj.primitive_poses.append(pose)
    return obj


def bin_walls(colour):
    a = math.radians(BIN_AZIMUTH[colour])
    cx, cy = polar(BIN_R, a)
    half, inner = (BIN_SIZE - BIN_WALL) / 2, BIN_SIZE - 2 * BIN_WALL
    walls = []
    for dx, dy, sx, sy in [(half, 0, BIN_WALL, BIN_SIZE), (-half, 0, BIN_WALL, BIN_SIZE),
                           (0, half, inner, BIN_WALL), (0, -half, inner, BIN_WALL)]:
        x, y = cx + dx * math.cos(a) - dy * math.sin(a), cy + dx * math.sin(a) + dy * math.cos(a)
        walls.append(((sx, sy, BIN_HEIGHT), x, y, BIN_HEIGHT / 2, a))
    return box(f'{colour}_bin', walls)


class Sorter(Node):

    def __init__(self):
        super().__init__('sort_cubes', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.bridge = CvBridge()
        self.image, self.k = None, None
        self.create_subscription(Image, 'overhead_camera/image_raw', self.on_image, 1)
        self.create_subscription(CameraInfo, 'overhead_camera/camera_info', self.on_info, 1)
        self.move_group = ActionClient(self, MoveGroup, 'move_action')
        self.grip = ActionClient(self, FollowJointTrajectory, 'gripper_controller/follow_joint_trajectory')
        self.scene = self.create_client(ApplyPlanningScene, 'apply_planning_scene')
        self.cubes = []  # names of the cube collision objects in the planning scene

    def on_image(self, msg):
        self.image = msg

    def on_info(self, msg):
        self.k = list(msg.k)

    def wait(self, future, timeout=120.0):
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        if not future.done():
            raise TimeoutError('no reply')
        return future.result()

    def sleep(self, seconds):
        """Wait in sim time."""
        end = self.get_clock().now() + Duration(seconds=seconds)
        while self.get_clock().now() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def move(self, q, speed=SPEED):
        """Plan and execute a joint goal through MoveIt. Returns True on success."""
        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = 'arm'
        req.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(joint_name=j, position=v, tolerance_above=0.01, tolerance_below=0.01, weight=1.0)
            for j, v in q.items()])]
        req.num_planning_attempts = 5
        req.allowed_planning_time = 5.0
        req.max_velocity_scaling_factor = speed
        req.max_acceleration_scaling_factor = speed
        req.start_state.is_diff = True  # start from the current joint states
        goal.planning_options.plan_only = False
        handle = self.wait(self.move_group.send_goal_async(goal))
        if not handle.accepted:
            self.get_logger().error('move_group rejected the goal')
            return False
        code = self.wait(handle.get_result_async()).result.error_code.val
        if code != MoveItErrorCodes.SUCCESS:
            self.get_logger().error(f'MoveIt failed with error code {code}')
        return code == MoveItErrorCodes.SUCCESS

    def to(self, x, y, z, speed=SPEED):
        return self.move(tcp_q(x, y, z), speed)

    def gripper(self, position):
        """Open or close. Closing on a cube stops short, and the PID keeps squeezing."""
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['gripper_joint']
        goal.trajectory.points = [JointTrajectoryPoint(
            positions=[position], velocities=[0.0], time_from_start=Duration(seconds=1.0).to_msg())]
        handle = self.wait(self.grip.send_goal_async(goal))
        self.wait(handle.get_result_async())
        self.sleep(0.3)

    def apply(self, world=(), attach=(), detach=()):
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.world.collision_objects = list(world)
        for name in attach:  # an existing world object moves onto the gripper
            scene.robot_state.attached_collision_objects.append(AttachedCollisionObject(
                link_name='tcp', object=CollisionObject(id=name, operation=CollisionObject.ADD),
                touch_links=GRIPPER_LINKS))
        for name in detach:  # back into the world
            scene.robot_state.attached_collision_objects.append(AttachedCollisionObject(
                link_name='tcp', object=CollisionObject(id=name, operation=CollisionObject.REMOVE)))
        if not self.wait(self.scene.call_async(ApplyPlanningScene.Request(scene=scene))).success:
            raise RuntimeError('move_group did not apply the planning scene change')

    def remove(self, names):
        self.apply(world=[CollisionObject(id=n, operation=CollisionObject.REMOVE) for n in names])

    def look(self):
        """Cubes the camera sees now, from an image taken after the arm stopped."""
        start, give_up = self.get_clock().now(), time.time() + 30
        while self.k is None or self.image is None or rclpy.time.Time.from_msg(self.image.header.stamp) <= start:
            if time.time() > give_up:
                raise RuntimeError('no image on overhead_camera/image_raw, is the sort world running?')
            rclpy.spin_once(self, timeout_sec=0.05)
        return detect_cubes(self.bridge.imgmsg_to_cv2(self.image, 'bgr8'), self.k)

    def run(self):
        for client, name in ((self.move_group, 'move_action'), (self.grip, 'gripper_controller')):
            if not client.wait_for_server(timeout_sec=60):
                raise RuntimeError(f'{name} is not up')
        if not self.scene.wait_for_service(timeout_sec=60):
            raise RuntimeError('apply_planning_scene is not up, is move_group running?')
        # A run that died mid-carry leaves its cubes in move_group, the held one on the gripper.
        # An empty id means all: detaching drops it into the world, then the world is cleared.
        self.apply(detach=[''])
        self.remove([''])
        ground = box('ground', [((2.0, 2.0, 0.02), 0, 0, -0.011, 0)])  # top 1 mm below base_link
        self.apply(world=[ground] + [bin_walls(c) for c in BIN_AZIMUTH])
        home = {j: 0.0 for j in LIMITS}

        for cycle in range(MAX_CYCLES):
            self.gripper(OPEN)
            if not self.move(home):
                return False
            seen, missed = [], []
            for colour, x, y in self.look():
                try:
                    tcp_q(x, y, CUBE / 2), tcp_q(x, y, ABOVE)
                    seen.append((colour, x, y))
                except ValueError as e:
                    self.get_logger().error(f'cannot reach the {colour} cube at ({x:.3f}, {y:.3f}): {e}')
                    missed.append(colour)
            if not seen:
                if not missed:
                    self.get_logger().info('no cubes left to sort')
                return not missed
            self.remove(self.cubes)
            self.cubes = [f'{c}_cube_{i}' for i, (c, _, _) in enumerate(seen)]
            self.apply(world=[box(n, [((CUBE, CUBE, CUBE), x, y, CUBE / 2, math.atan2(y, x))])
                              for n, (_, x, y) in zip(self.cubes, seen)])

            (colour, x, y), name = seen[0], self.cubes[0]
            bx, by = polar(BIN_R, math.radians(BIN_AZIMUTH[colour]))  # the bin is chosen by colour alone
            self.get_logger().info(f'cycle {cycle + 1}: {colour} cube at ({x:.3f}, {y:.3f}) m '
                                   f'-> {colour} bin at ({bx:.3f}, {by:.3f}) m')
            if not (self.to(x, y, ABOVE) and self.to(x, y, CUBE / 2)):
                continue
            self.gripper(CLOSED)
            self.apply(attach=[name])
            ok = self.to(x, y, ABOVE, CARRY_SPEED) and self.to(bx, by, ABOVE, CARRY_SPEED)
            self.gripper(OPEN)
            self.apply(detach=[name])
            self.remove([name])
            self.cubes.remove(name)
            if not ok:
                self.get_logger().error(f'lost the {colour} cube on the way to its bin')
        self.get_logger().error(f'cubes still left after {MAX_CYCLES} cycles')
        return False


def main():
    rclpy.init()
    node = Sorter()
    try:
        ok = node.run()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
