#!/usr/bin/env python3
"""Sort the red, green and blue cubes into the bins of the same colour.

    ros2 launch fabri_arm_description sim.launch.py world:=sort
    ros2 launch fabri_arm_moveit_config move_group.launch.py
    ros2 run fabri_arm_description sort_cubes.py

The overhead camera finds each cube and its colour, and the colour alone picks the bin. ArUco tags
give the camera's pose (two anchors at measured spots) and each bin's colour and place (one tag
per bin), so neither is hardcoded. MoveIt plans every move around the ground, the bins and the
cubes, with the held cube attached to the gripper. The node owns move_group's planning scene and
clears it first. Exits 0 once the camera sees no cube left to sort, and 1 if a bin is missing or
out of reach, a cube is out of reach, a bin holds a cube of another colour or cubes are left
after MAX_CYCLES.
"""
import math
import sys
import time
from collections import Counter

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
from sensor_msgs.msg import CameraInfo, Image, JointState
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectoryPoint

CUBE = 0.025  # m, side
# Bins in worlds/sort.world: open-topped, 60 mm square, 3 mm walls
BIN_SIZE, BIN_WALL, BIN_HEIGHT = 0.06, 0.003, 0.03
# ArUco tags (DICT_4X4_50) lying flat on the table. Sizes are the black square's side. The two
# anchors are the frame of reference: measured once in base_link, they give the camera's pose, so
# the camera can sit anywhere above the table. A bin tag's ID says the bin's colour, and the tag
# lies TAG_OFFSET out from the bin's centre along the tag's x (the marker's right).
MARKERS = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
ANCHORS = {0: (0.05, 0.30, 0.0), 1: (0.38, -0.30, 0.0)}  # x, y (m) and yaw (rad) in base_link
ANCHOR_SIZE, BIN_TAG_SIZE = 0.06, 0.04
BIN_MARKERS = {10: 'red', 11: 'green', 12: 'blue'}
TAG_OFFSET = 0.065
TAG_Z = 0.001  # m, the tags' top face
ABOVE = 0.08            # m, tcp height for travel: a held cube clears the bin walls
OPEN, CLOSED = 0.72, 0.0  # gripper_joint, rad
HOLD_MIN = 0.30  # rad, gripper_joint stops above this on a cube (0.445 on a 25 mm one), empty jaws close to 0
GRIPPER_LINKS = ['gripper_base_link', 'tcp', 'finger_left_link', 'finger_right_link',
                 'finger_left_rocker_link', 'finger_right_rocker_link',
                 'finger_left_jaw_link', 'finger_right_jaw_link']
MAX_CYCLES = 6          # a failed pick is retried on the next cycle, but not forever
# MoveIt speed scaling. Carrying is slower: a fast swing makes the mimic finger's stiff
# velocity servo chatter against the cube, which walks it along the jaws (11 mm at 1.5 s per
# lane-to-bin swing, under 0.5 mm at 4 s, the speed of 0.1).
SPEED, CARRY_SPEED = 0.3, 0.1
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


def markers(bgr):
    """Corners (4×2 px, in ArUco order) of each tag in view, by ID."""
    params = cv2.aruco.DetectorParameters()
    # Of OpenCV's corner refinements, AprilTag's measured best on small tags: SUBPIX skews 40 mm tags by 2°
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_APRILTAG
    corners, ids, _ = cv2.aruco.ArucoDetector(MARKERS, params).detectMarkers(bgr)
    return {} if ids is None else {int(i): c.reshape(4, 2) for i, c in zip(ids.ravel(), corners)}


def tag_corners(x, y, yaw, side):
    """A flat tag's corners in base_link in ArUco order: top left, top right, bottom right, bottom left.

    The marker's right points along yaw and its top 90° to the left of that.
    """
    h, c, s = side / 2, math.cos(yaw), math.sin(yaw)
    return np.array([(x + c * u - s * v, y + s * u + c * v, TAG_Z) for u, v in ((-h, h), (h, h), (h, -h), (-h, -h))])


def camera_pose(bgr, k, d):
    """The camera as (K, D, R, c), measured from the anchor tags.

    k and d are CameraInfo.k and CameraInfo.d. R turns base_link vectors into the camera frame and c
    is the camera's centre in base_link (m).
    """
    k = np.reshape(np.asarray(k, float), (3, 3))
    d = np.asarray(d, float) if len(d) else np.zeros(5)
    seen = markers(bgr)
    missing = [i for i in ANCHORS if i not in seen]
    if missing:
        raise RuntimeError(f'anchor markers {missing} are not in view')
    ok, rvec, tvec = cv2.solvePnP(np.vstack([tag_corners(*ANCHORS[i], ANCHOR_SIZE) for i in ANCHORS]),
                                  np.vstack([seen[i] for i in ANCHORS]).astype(float), k, d,
                                  flags=cv2.SOLVEPNP_SQPNP)
    if not ok:
        raise RuntimeError('cannot find the camera pose from the anchor markers')
    r = cv2.Rodrigues(rvec)[0]
    return k, d, r, -r.T @ tvec.ravel()


def table_points(cam, uv, h):
    """Where the rays through pixels uv (N×2) meet the plane z = h, as N×2 (m) in base_link."""
    k, d, r, c = cam
    n = cv2.undistortPoints(np.asarray(uv, float).reshape(-1, 1, 2), k, d).reshape(-1, 2)
    rays = np.column_stack([n, np.ones(len(n))]) @ r  # each row is R^T (x_n, y_n, 1)
    return c[:2] + (h - c[2]) / rays[:, 2:] * rays[:, :2]


def pixels(cam, points):
    """Where points (N×3, m in base_link) show in the image, as N×2 px. The inverse of table_points()."""
    k, d, r, c = cam
    return cv2.projectPoints(np.asarray(points, float), cv2.Rodrigues(r)[0], -r @ c, k, d)[0].reshape(-1, 2)


def detect_cubes(bgr, cam, bins=None):
    """Cubes the overhead camera sees, as (colour, x, y) of each centre in base_link (m).

    cam is camera_pose()'s and bins detect_bins()'s. Each bin is blanked out of its own colour's
    mask, so a cube already in its bin is not reported and one touching it outside stays a blob of
    its own. Only blobs about the size of a cube's top face count. The arm's blue gripper, seen
    from above at home, can pass too. Being much closer to the camera, it maps to a point behind
    the waist axis (about x = -0.1 m), where no cube or bin is, so blue blobs there are dropped.
    """
    area = (CUBE * cam[0][0, 0] / (cam[3][2] - CUBE)) ** 2  # px, a cube's top face
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    found = []
    for colour, bands in HUES.items():
        mask = np.zeros(hsv.shape[:2], np.uint8)
        for lo, hi in bands:
            mask |= cv2.inRange(hsv, (lo, 100, 50), (hi, 255, 255))
        if bins and colour in bins:
            # Walls from floor to top, 2 mm wider, so no sliver of wall joins a touching cube to the bin. That
            # also hides the strip of the cube in front of the wall, so its centre comes out up to 4 mm out.
            foot = tag_corners(*bins[colour], BIN_SIZE + 0.004)
            hull = cv2.convexHull(np.round(pixels(cam, np.vstack([foot, foot + (0, 0, BIN_HEIGHT)]))).astype(np.int32))
            cv2.fillConvexPoly(mask, hull, 0)
        for contour in cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
            m = cv2.moments(contour)
            if 0.5 * area <= m['m00'] <= 2 * area:
                # Off the nadir the blob takes in the near side faces too. A cube is centrally symmetric, so
                # the outline's centroid is the image of its centre, half a cube up, not of its top face.
                [(x, y)] = table_points(cam, [(m['m10'] / m['m00'], m['m01'] / m['m00'])], CUBE / 2)
                # shortcut: a blue blob behind the waist axis is taken to be the arm's own gripper, so a blue
                # cube knocked behind the base goes unreported. Mask the gripper's spot in the home image to upgrade.
                if x > 0 or colour != 'blue':
                    found.append((colour, float(x), float(y)))
    return found


def detect_bins(bgr, cam):
    """Bins found by their tags, as {colour: (x, y, yaw)} of each centre in base_link (m, rad)."""
    bins = {}
    for i, corners in markers(bgr).items():
        if i in BIN_MARKERS:
            tl, tr, br, bl = table_points(cam, corners, TAG_Z)
            right = tr - tl + br - bl
            yaw = math.atan2(right[1], right[0])
            x, y = (tl + tr + br + bl) / 4
            bins[BIN_MARKERS[i]] = (float(x - TAG_OFFSET * math.cos(yaw)), float(y - TAG_OFFSET * math.sin(yaw)), yaw)
    return bins


def reach_mask(cam, shape):
    """Where in the image (bool, shape h×w) a cube's centre could be picked: tcp_q() reaches it at the
    grasp and at travel height, the test run() puts each cube to.
    """
    v, u = np.mgrid[:shape[0], :shape[1]]
    ok = []
    for x, y in table_points(cam, np.column_stack([u.ravel(), v.ravel()]), CUBE / 2):
        try:
            tcp_q(x, y, CUBE / 2), tcp_q(x, y, ABOVE)
            ok.append(True)
        except ValueError:
            ok.append(False)
    return np.reshape(ok, shape)


def annotate(bgr, cam, cubes, bins, pick=None, reach=None):
    """A copy of the camera image showing what the sorter found: each cube and bin, labelled with its
    colour and place (mm), an arrow from the cube being picked to the bin its colour chose, and the
    part of the table the arm can't reach (reach_mask()'s) darkened."""
    img = bgr.copy()
    if reach is not None:
        img[~reach] //= 2
        edge = cv2.findContours(reach.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
        cv2.drawContours(img, edge, -1, (255, 255, 255), 1, cv2.LINE_AA)
    ink = {'red': (40, 40, 230), 'green': (40, 180, 40), 'blue': (230, 110, 30)}  # BGR

    def px(*points):  # OpenCV's drawing wants plain int tuples
        return [(int(round(u)), int(round(v))) for u, v in pixels(cam, points)]

    def label(text, u, v, colour):
        for thick, bgr_ in ((3, (0, 0, 0)), (1, ink[colour])):  # outlined, so it reads on any background
            cv2.putText(img, text, (u, v), cv2.FONT_HERSHEY_SIMPLEX, 0.4, bgr_, thick, cv2.LINE_AA)

    for colour, (x, y, _) in bins.items():
        [(u, v)] = px((x, y, 0.0))
        cv2.drawMarker(img, (u, v), ink[colour], cv2.MARKER_CROSS, 14, 2)
        label(f'{colour} bin', u + 8, v - 8, colour)
    for colour, x, y in cubes:
        [(u, v)] = px((x, y, CUBE / 2))
        cv2.circle(img, (u, v), 16, ink[colour], 2, cv2.LINE_AA)
        label(f'{colour} {1000 * x:.0f}, {1000 * y:.0f} mm', u + 20, v + 4, colour)
    if pick:
        colour, x, y = pick
        cv2.arrowedLine(img, *px((x, y, CUBE / 2), (*bins[colour][:2], 0.0)), ink[colour], 2, cv2.LINE_AA,
                        tipLength=0.08)
    return img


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


def bin_offset(x, y, bin_pose):
    """Where (x, y) lies from a bin's centre along the bin's own x and y (m). bin_pose is (x, y, yaw)."""
    bx, by, a = bin_pose
    dx, dy = x - bx, y - by
    return dx * math.cos(a) + dy * math.sin(a), dy * math.cos(a) - dx * math.sin(a)


def blocked_bins(seen, found, bins):
    """Colours in seen whose bin holds a cube of another colour. seen and found are (colour, x, y) lists,
    bins detect_bins()'s. A drop into such a bin would bury that cube out of the camera's sight."""
    return {c for c, _, _ in seen for o, x, y in found
            if o != c and max(map(abs, bin_offset(x, y, bins[c]))) < BIN_SIZE / 2 - BIN_WALL}


def bin_walls(colour, cx, cy, a):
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
        self.image, self.k, self.d, self.grip_q = None, None, None, None
        self.create_subscription(Image, 'overhead_camera/image_raw', self.on_image, 1)
        self.create_subscription(CameraInfo, 'overhead_camera/camera_info', self.on_info, 1)
        self.create_subscription(JointState, 'joint_states', self.on_joints, 10)
        self.move_group = ActionClient(self, MoveGroup, 'move_action')
        self.grip = ActionClient(self, FollowJointTrajectory, 'gripper_controller/follow_joint_trajectory')
        self.scene = self.create_client(ApplyPlanningScene, 'apply_planning_scene')
        self.detections = self.create_publisher(Image, 'overhead_camera/detections', 1)
        self.cubes = []  # names of the cube collision objects in the planning scene

    def on_image(self, msg):
        self.image = msg

    def on_info(self, msg):
        self.k, self.d = list(msg.k), list(msg.d)

    def on_joints(self, msg):
        if 'gripper_joint' in msg.name:
            self.grip_q = msg.position[msg.name.index('gripper_joint')]

    def holding(self):
        """Whether the closed jaws stopped on a cube."""
        return self.grip_q is not None and self.grip_q > HOLD_MIN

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
        """The camera's view now (BGR), from an image taken after the arm stopped."""
        start, give_up = self.get_clock().now(), time.time() + 30
        while self.k is None or self.image is None or rclpy.time.Time.from_msg(self.image.header.stamp) <= start:
            if time.time() > give_up:
                raise RuntimeError('no image on overhead_camera/image_raw, is the sort world running?')
            rclpy.spin_once(self, timeout_sec=0.05)
        return self.bridge.imgmsg_to_cv2(self.image, 'bgr8')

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
        self.apply(world=[ground])
        home = {j: 0.0 for j in LIMITS}
        self.gripper(OPEN)
        if not self.move(home):
            return False
        # Neither the camera nor the bins move, so one look at home finds both
        view = self.look()
        cam = camera_pose(view, self.k, self.d)
        reach = reach_mask(cam, view.shape[:2])
        bins = detect_bins(view, cam)
        for colour in BIN_MARKERS.values():
            if colour not in bins:
                self.get_logger().error(f'no {colour} bin in view')
                return False
            x, y, _ = bins[colour]
            try:
                tcp_q(x, y, ABOVE)
            except ValueError as e:
                self.get_logger().error(f'cannot reach the {colour} bin at ({x:.3f}, {y:.3f}): {e}')
                return False
        self.apply(world=[bin_walls(c, *pose) for c, pose in bins.items()])

        misses = Counter()  # by colour, so a cube that can't be picked waits behind the others
        for cycle in range(MAX_CYCLES + 1):  # the last one only looks, so the last pick counts
            self.gripper(OPEN)
            if not self.move(home):
                return False
            seen, missed = [], []
            view = self.look()
            found = detect_cubes(view, cam, bins)
            for colour, x, y in found:
                try:
                    tcp_q(x, y, CUBE / 2), tcp_q(x, y, ABOVE)
                    seen.append((colour, x, y))
                except ValueError as e:
                    self.get_logger().error(f'cannot reach the {colour} cube at ({x:.3f}, {y:.3f}): {e}')
                    missed.append(colour)
            blocked = blocked_bins(seen, found, bins)
            for colour in blocked:
                self.get_logger().error(f'the {colour} bin holds a cube of another colour')
            missed += blocked
            seen = sorted((s for s in seen if s[0] not in blocked), key=lambda s: misses[s[0]])
            pick = seen[0] if seen and cycle < MAX_CYCLES else None
            shown = self.bridge.cv2_to_imgmsg(annotate(view, cam, found, bins, pick, reach), 'bgr8')
            shown.header = self.image.header
            self.detections.publish(shown)
            if not seen:
                if not missed:
                    self.get_logger().info('no cubes left to sort')
                return not missed
            if cycle == MAX_CYCLES:
                break
            self.remove(self.cubes)
            self.cubes = [f'{c}_cube_{i}' for i, (c, _, _) in enumerate(seen)]
            self.apply(world=[box(n, [((CUBE, CUBE, CUBE), x, y, CUBE / 2, math.atan2(y, x))])
                              for n, (_, x, y) in zip(self.cubes, seen)])

            (colour, x, y), name = seen[0], self.cubes[0]
            bx, by, _ = bins[colour]  # the bin is chosen by colour alone
            self.get_logger().info(f'cycle {cycle + 1}: {colour} cube at ({x:.3f}, {y:.3f}) m '
                                   f'-> {colour} bin at ({bx:.3f}, {by:.3f}) m')
            reached = self.to(x, y, ABOVE) and self.to(x, y, CUBE / 2)
            if reached:
                self.gripper(CLOSED)
            if not (reached and self.holding()):  # blocked by a corner, knocked away or misjudged: look again
                self.get_logger().error(f'missed the {colour} cube')
                misses[colour] += 1
                self.remove([name])  # the jaws may be inside its box, and MoveIt won't plan a move out of one
                self.cubes.remove(name)
                continue
            self.apply(attach=[name])
            ok = self.to(x, y, ABOVE, CARRY_SPEED) and self.to(bx, by, ABOVE, CARRY_SPEED) and self.holding()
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
