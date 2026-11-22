#!/usr/bin/env python3
"""Check the arm in Gazebo, with sim.launch.py already running.

    ros2 launch fabri_arm_description sim.launch.py          # add gui:=false to run headless
    ros2 run fabri_arm_description sim_check.py

Each check prints PASS or FAIL with its numbers. The exit code is 1 if any check fails.
"""
import math
import subprocess
import sys
import time
import traceback
from types import SimpleNamespace

import numpy as np
import rclpy
from control_msgs.action import FollowJointTrajectory
from gz.msgs.entity_factory_pb2 import EntityFactory
from gz.msgs.entity_pb2 import Entity
from gz.msgs.pose_v_pb2 import Pose_V
from gz.transport import Node as GzNode
from google.protobuf import text_format
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from trajectory_msgs.msg import JointTrajectoryPoint
from urdf_parser_py.urdf import URDF

from sort_cubes import CLOSED, HOLD_MIN

ARM = ['waist_joint', 'shoulder_joint', 'elbow_joint', 'wrist_roll_joint', 'wrist_pitch_joint']
DEG = math.pi / 180

# Firmware IK, moveToPos() in my-first-robotic-arm codes/servo.c (as in test/test_firmware_fk.py)
LINK = 12.0  # cm, upper arm and forearm
OFFSET = {'waist_joint': 90, 'shoulder_joint': 90, 'elbow_joint': 45, 'wrist_pitch_joint': 90}
# Wrist targets (cm from the shoulder) from test/test_firmware_fk.py, raised where needed so the
# fingertips (13 cm below the wrist when pointing down) stay clear of the ground
TARGETS = [(0, 15, 5), (15, 0, 5), (-10, 10, 4), (10, 12, 3), (0, 18, 10)]

CUBE = 0.025               # m, side
CUBE_MASS = 0.019          # kg, solid PLA
CUBE_AZIMUTH = 17.5 * DEG  # midway between the base legs at -20° and 55°
CUBE_REACH = 13.0          # cm, wrist centre in front of the shoulder
LIFT = 6.0                 # cm
CUBE_SDF = f"""<?xml version="1.0"?>
<sdf version="1.6"><model name="test_cube"><link name="link">
  <inertial><mass>{CUBE_MASS}</mass>
    <inertia><ixx>{CUBE_MASS * CUBE**2 / 6}</ixx><iyy>{CUBE_MASS * CUBE**2 / 6}</iyy>
      <izz>{CUBE_MASS * CUBE**2 / 6}</izz></inertia></inertial>
  <collision name="collision"><geometry><box><size>{CUBE} {CUBE} {CUBE}</size></box></geometry>
    <surface><friction><ode><mu>1.0</mu><mu2>1.0</mu2></ode></friction>
      <contact><ode><kp>1e6</kp><kd>100.0</kd><min_depth>0.001</min_depth><max_vel>0.0</max_vel></ode></contact>
    </surface></collision>
  <visual name="visual"><geometry><box><size>{CUBE} {CUBE} {CUBE}</size></box></geometry>
    <material><ambient>0.8 0.1 0.1 1</ambient><diffuse>0.8 0.1 0.1 1</diffuse></material></visual>
</link></model></sdf>"""


def firmware_q(x, y, z):
    """URDF joint angles (rad) that the firmware would command for a wrist target in cm."""
    h = math.hypot(x, y)
    b = math.degrees(math.atan2(y, x))
    l = math.hypot(z, h)
    phi = math.degrees(math.atan2(z, h))
    t1 = math.degrees(math.acos((LINK**2 + l * l - LINK**2) / (2 * LINK * l)))
    t2 = math.degrees(math.acos((LINK**2 + LINK**2 - l * l) / (2 * LINK * LINK)))
    servo = {'waist_joint': b, 'shoulder_joint': t1 + phi,
             'elbow_joint': 225 - t2, 'wrist_pitch_joint': 180 - t1 - t2 - phi}
    assert all(0 <= s <= 180 for s in servo.values()), servo
    q = {j: (servo[j] - OFFSET[j]) * DEG for j in servo}
    q['wrist_roll_joint'] = 0.0
    return q


def z_axis(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])


class Checker(Node):

    def __init__(self, world='arm_test', name='sim_check'):
        super().__init__(name, parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.joints = {}      # name -> (position, velocity, effort)
        self.samples = None   # list of joint dicts while recording
        self.limits = {}      # name -> (lower, upper, effort)
        self.results = []
        self.target = {j: 0.0 for j in ARM}
        self.create_subscription(JointState, 'joint_states', self.on_joints, 50)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, 'robot_description', self.on_urdf, latched)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.arm = ActionClient(self, FollowJointTrajectory, 'arm_controller/follow_joint_trajectory')
        self.grip = ActionClient(self, FollowJointTrajectory, 'gripper_controller/follow_joint_trajectory')
        self.poses = {}       # Gazebo model or link name -> gz Pose, links relative to their model
        # Gazebo services and ground-truth poses come straight from gz-transport
        self.world = f'/world/{world}'
        self.gz = GzNode()
        self.gz.subscribe(Pose_V, f'{self.world}/pose/info', self.on_poses)

    # ---- plumbing ----

    def on_joints(self, msg):
        for i, name in enumerate(msg.name):
            self.joints[name] = (msg.position[i], msg.velocity[i] if msg.velocity else 0.0,
                                 msg.effort[i] if msg.effort else 0.0)
        if self.samples is not None:
            self.samples.append(dict(self.joints))

    def on_poses(self, msg):
        self.poses.update({p.name: p for p in msg.pose})

    def gz_ready(self, timeout):
        end = time.time() + timeout
        while time.time() < end:
            if f'{self.world}/create' in self.gz.service_list() and 'fabri_arm' in self.poses:
                return True
            time.sleep(0.1)
        return False

    def gz_call(self, service, request):
        """Call a Gazebo service that answers with a Boolean. Through the gz CLI: a request from
        this process can stall behind the pose callback and time out."""
        out = subprocess.run(
            ['gz', 'service', '-s', f'{self.world}/{service}', '--reqtype', f'gz.msgs.{type(request).__name__}',
             '--reptype', 'gz.msgs.Boolean', '--timeout', '5000',
             '--req', text_format.MessageToString(request, as_one_line=True)],
            capture_output=True, text=True, timeout=30).stdout
        return 'data: true' in out

    def destroy_node(self):
        self.gz.unsubscribe(f'{self.world}/pose/info')  # a pose callback during interpreter exit crashes it
        super().destroy_node()

    def on_urdf(self, msg):
        for j in URDF.from_xml_string(msg.data).joints:
            if j.limit is not None:
                self.limits[j.name] = (j.limit.lower, j.limit.upper, j.limit.effort)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def wait(self, future, timeout=30.0):
        end = time.time() + timeout
        while not future.done():
            if time.time() > end:
                raise TimeoutError('no reply')
            rclpy.spin_once(self, timeout_sec=0.01)
        return future.result()

    def sleep(self, seconds):
        """Wait in sim time, so a slow simulation still gets the full time."""
        start = self.now()
        end = time.time() + 10 * seconds + 10
        while self.now() - start < seconds and time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.01)

    def record(self, seconds):
        self.samples = []
        self.sleep(seconds)
        samples, self.samples = self.samples, None
        return samples

    def check(self, name, ok, detail):
        print(f"{'PASS' if ok else 'FAIL'}  {name}: {detail}", flush=True)
        self.results.append(bool(ok))

    def pos(self, joint):
        return self.joints[joint][0]

    def move(self, duration, **targets):
        """Run a one-point trajectory, then settle for 0.5 s. Returns the joint samples."""
        self.target.update(targets)
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ARM
        goal.trajectory.points = [JointTrajectoryPoint(
            positions=[self.target[j] for j in ARM], velocities=[0.0] * len(ARM),
            time_from_start=Duration(seconds=duration).to_msg())]
        self.samples = []
        handle = self.wait(self.arm.send_goal_async(goal))
        if not handle.accepted:
            raise RuntimeError('arm goal rejected')
        self.wait(handle.get_result_async(), timeout=duration * 10 + 20)
        self.sleep(0.5)
        samples, self.samples = self.samples, None
        return samples

    def gripper(self, position, duration=1.0):
        """Open or close. The URDF caps the torque at the SG90's 0.18 N m, and stopping on an object
        counts as success. Returns the joint effort and whether it stopped short (stalled)."""
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['gripper_joint']
        goal.trajectory.points = [JointTrajectoryPoint(
            positions=[position], velocities=[0.0], time_from_start=Duration(seconds=duration).to_msg())]
        handle = self.wait(self.grip.send_goal_async(goal))
        if not handle.accepted:
            raise RuntimeError('gripper goal rejected')
        self.wait(handle.get_result_async(), timeout=30)
        self.sleep(0.3)
        return SimpleNamespace(effort=self.joints['gripper_joint'][2],
                               stalled=abs(self.pos('gripper_joint') - position) > 2 * DEG)

    def transform(self, child):
        return self.tf.lookup_transform('base_link', child, Time()).transform

    def entity(self, name):
        """Success, position and z-axis of a Gazebo model, or of a link in the arm's frame."""
        self.sleep(0.05)  # let a fresh pose message arrive
        pose = self.poses.get(name)
        if pose is None:
            return False, None, None
        p = pose.position
        return True, np.array([p.x, p.y, p.z]), z_axis(pose.orientation)

    def cube_offset(self):
        """Cube centre relative to the tcp, and the cube's tilt in degrees."""
        _, cube, up = self.entity('test_cube')
        tcp = self.transform('tcp').translation
        return cube - np.array([tcp.x, tcp.y, tcp.z]), math.degrees(math.acos(min(1.0, abs(up[2])))), cube

    def mimic_finger(self):
        name = next((n for n in self.joints if n.startswith('finger_right_joint')), None)
        return name and self.pos(name)


def run(node):
    # 1. Spawn: joints, limits and controllers come up
    end = time.time() + 60
    needed = ARM + ['gripper_joint']
    while time.time() < end and not (node.limits and all(j in node.joints for j in needed)):
        rclpy.spin_once(node, timeout_sec=0.1)
    servers = node.arm.wait_for_server(timeout_sec=30) and node.grip.wait_for_server(timeout_sec=30)
    services = node.gz_ready(timeout=30)
    ok, base0, _ = node.entity('fabri_arm') if services else (False, None, None)
    node.check('1 spawn', servers and services and ok and all(j in node.joints for j in needed),
               f'{len(node.joints)} joints on /joint_states, controllers and Gazebo services up')
    if not node.results[-1]:
        return

    # 2. Hold home. The arm may have sagged before the controllers started, so go home first.
    node.move(3.0, **{j: 0.0 for j in ARM})
    samples = node.record(5.0)
    drift = max(abs(s[j][0]) for s in samples for j in ARM) / DEG
    effort = {j: np.mean([s[j][2] for s in samples]) for j in ARM}
    node.check('2 hold home 5 s', drift <= 0.5,
               f'max deviation {drift:.2f}°, mean efforts ' +
               ', '.join(f'{j.split("_joint")[0]} {e:+.3f}' for j, e in effort.items()) + ' N m')

    # 3. Sweep each arm joint to 80 % of each limit and back
    for j in ARM:
        lower, upper, limit = node.limits[j]
        lines, ok = [], True
        for end_value in (lower, upper):
            target = 0.8 * end_value
            start = node.pos(j)
            duration = max(1.5, abs(target - start) / 1.0)
            samples = node.move(duration, **{j: target})
            node.sleep(0.5)
            error = abs(node.pos(j) - target) / DEG
            direction = math.copysign(1.0, target - start)
            overshoot = max(0.0, max((s[j][0] - target) * direction for s in samples)) / DEG
            peak = max(abs(s[j][2]) for s in samples)
            ok &= error <= 1.0 and overshoot <= 5.0
            lines.append(f'{target / DEG:+.0f}°: error {error:.2f}°, overshoot {overshoot:.1f}°, '
                         f'peak effort {peak:.3f}/{limit} N m')
            node.move(duration, **{j: 0.0})
        node.check(f'3 sweep {j}', ok, ' | '.join(lines))

    # 4. Worst-case gravity loads, held for 3 s
    for name, pose, joint in [
            ('arm level forward', {'shoulder_joint': -85 * DEG}, 'shoulder_joint'),
            ('forearm level', {'elbow_joint': 90 * DEG}, 'elbow_joint'),
            ('gripper level forward', {'wrist_pitch_joint': -85 * DEG}, 'wrist_pitch_joint'),
            ('gripper level back', {'wrist_pitch_joint': 85 * DEG}, 'wrist_pitch_joint')]:
        node.move(2.5, **pose)
        samples = node.record(3.0)
        dev = max(abs(s[j][0] - node.target[j]) for s in samples for j in ARM) / DEG
        load = np.mean([abs(s[joint][2]) for s in samples])
        limit = node.limits[joint][2]
        node.check(f'4 gravity: {name}', dev <= 2.0,
                   f'max deviation {dev:.2f}°, {joint} holds {load:.3f} N m = {100 * load / limit:.0f} % of {limit} N m')
        node.move(2.5, **{j: 0.0 for j in ARM})

    # 5. Firmware IK targets: joints reach them and the gripper points down
    for x, y, z in TARGETS:
        q = firmware_q(x, y, z)
        node.move(3.0, **q)
        error = max(abs(node.pos(j) - q[j]) for j in ARM) / DEG
        down = z_axis(node.transform('gripper_base_link').rotation)
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, -down[2]))))
        node.check(f'5 firmware target ({x}, {y}, {z}) cm', error <= 1.0 and tilt <= 2.0,
                   f'max joint error {error:.2f}°, gripper {tilt:.2f}° from straight down')
    node.move(3.0, **{j: 0.0 for j in ARM})

    # 6. Gripper opens and closes, the mimic finger follows, and the 4-bar keeps the jaws upright
    for name, position in (('open', node.limits['gripper_joint'][1]), ('closed', 0.0)):
        result = node.gripper(position)
        g, f = node.pos('gripper_joint'), node.mimic_finger()
        body = node.entity('gripper_base_link')[2]
        jaws = [math.degrees(math.acos(min(1.0, abs(node.entity(f'finger_{side}_jaw_link')[2] @ body))))
                for side in ('left', 'right')]
        ok = f is not None and abs(g - position) <= 2 * DEG and abs(g - f) <= 2 * DEG and max(jaws) <= 5.0
        node.check(f'6 gripper {name}', ok,
                   f'gripper_joint {g / DEG:.1f}° (target {position / DEG:.1f}°), mimic finger '
                   f'{"missing" if f is None else f"{f / DEG:.1f}°"}, effort {result.effort:.3f} N m, '
                   f'jaws {jaws[0]:.1f}° and {jaws[1]:.1f}° off the gripper axis')

    # 7. Pick up a cube
    cube_lift(node)
    ok, base1, _ = node.entity('fabri_arm')
    node.check('1b arm still fixed to the world', ok and np.linalg.norm(base1 - base0) < 0.001,
               f'base moved {1000 * np.linalg.norm(base1 - base0):.2f} mm over the whole run')


def cube_lift(node):
    shoulder_z = node.transform('upper_arm_link').translation.z
    home_tcp = node.transform('tcp').translation
    home_wrist = node.transform('gripper_base_link').translation
    tcp_reach = home_tcp.z - home_wrist.z          # wrist centre to tcp along the gripper
    b = CUBE_AZIMUTH + 90 * DEG                    # firmware base angle
    fx, fy = CUBE_REACH * math.cos(b), CUBE_REACH * math.sin(b)

    def pose(tcp_z):
        return firmware_q(fx, fy, 100 * (tcp_z + tcp_reach - shoulder_z))

    grasp_z = CUBE / 2
    node.gripper(node.limits['gripper_joint'][1])
    node.move(3.0, **pose(grasp_z + LIFT / 100))
    node.move(2.0, **pose(grasp_z))
    tcp = node.transform('tcp').translation
    grasp_z += CUBE / 2 - tcp.z                    # correct for the CAD offsets once
    node.move(1.5, **pose(grasp_z))
    tcp = node.transform('tcp').translation
    tcp_grasp = np.array([tcp.x, tcp.y, tcp.z])
    node.move(2.0, **pose(grasp_z + LIFT / 100))

    req = EntityFactory(sdf=CUBE_SDF, name='test_cube')
    req.pose.position.x = float(tcp_grasp[0])
    req.pose.position.y = float(tcp_grasp[1])
    req.pose.position.z = CUBE / 2 + 0.001
    req.pose.orientation.z = math.sin(CUBE_AZIMUTH / 2)
    req.pose.orientation.w = math.cos(CUBE_AZIMUTH / 2)
    if not node.gz_call('create', req):
        node.check('7 cube lift', False, 'could not spawn the cube')
        return
    node.sleep(1.0)
    _, cube0, _ = node.entity('test_cube')

    node.move(2.0, **pose(grasp_z))
    closed = node.gripper(CLOSED)
    held_q = node.pos('gripper_joint')             # sort_cubes.py's test for a held cube
    grip_offset, grip_tilt, _ = node.cube_offset()

    node.move(2.0, **pose(grasp_z + LIFT / 100))
    lift_offset, lift_tilt, _ = node.cube_offset()
    shift = lift_offset - grip_offset                 # how the cube moved in the jaws while lifting
    slip, tilt, worst_tilt, end = 0.0, lift_tilt, max(grip_tilt, lift_tilt), node.now() + 3.0
    while node.now() < end:                           # and whether it keeps moving while held
        offset, tilt, cube = node.cube_offset()
        slip = max(slip, np.linalg.norm(offset - lift_offset))
        worst_tilt = max(worst_tilt, tilt)
        node.sleep(0.1)
    rise = cube[2] - cube0[2]
    node.check('7 cube lift', rise >= 0.04 and slip <= 0.002 and np.linalg.norm(shift) <= 0.003
               and worst_tilt <= 5.0 and held_q > HOLD_MIN,
               f'cube {1000 * np.linalg.norm(cube0[:2] - tcp_grasp[:2]):.1f} mm from the tcp before the grasp, '
               f'gripper stalled={closed.stalled} at {held_q:.3f} rad (held above {HOLD_MIN}) '
               f'with {closed.effort:.3f} N m, rise {100 * rise:.1f} cm | while lifting the cube moved '
               f'{1000 * np.linalg.norm(shift[:2]):.1f} mm sideways and {1000 * shift[2]:+.1f} mm vertically '
               f'in the jaws, tilt {grip_tilt:.1f}° -> {lift_tilt:.1f}° | then slipped {1000 * slip:.1f} mm '
               f'over a 3 s hold, tilt {tilt:.1f}°')

    node.gripper(node.limits['gripper_joint'][1])
    node.move(3.0, **{j: 0.0 for j in ARM})
    node.gripper(0.0)
    node.gz_call('remove', Entity(name='test_cube', type=Entity.MODEL))


def main():
    rclpy.init()
    node = Checker()
    try:
        run(node)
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
