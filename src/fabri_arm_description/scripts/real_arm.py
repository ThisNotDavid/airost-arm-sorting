#!/usr/bin/env python3
import sys

import rclpy
from builtin_interfaces.msg import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from sim_check import OFFSET
from sort_cubes import CLOSED, DEG, OPEN, tcp_q

JOINTS = ['waist_joint', 'shoulder_joint', 'elbow_joint', 'wrist_roll_joint', 'wrist_pitch_joint']
SERVO_ZERO = {**OFFSET, 'wrist_roll_joint': 90}
TRIM = dict.fromkeys(JOINTS, 0.0)
GRIP_OPEN, GRIP_CLOSED = 90.0, 0.0
GRIP_AT = 0.6
PERIOD = 0.05
LAG = Duration(nanosec=100_000_000)


def servo_line(q):
    servo = [q[j] / DEG + SERVO_ZERO[j] + TRIM[j] for j in JOINTS]
    servo.append(GRIP_CLOSED if q['gripper_joint'] < GRIP_AT else GRIP_OPEN)
    return ' '.join(str(min(max(round(s * 10), 0), 1800)) for s in servo)


def servo_q(line):
    words = line.split()
    if len(words) != 7 or words[0] != 'S':
        return None
    try:
        servo = [int(w) / 10 for w in words[1:]]
    except ValueError:
        return None
    if not all(0 <= s <= 180 for s in servo):
        return None
    q = {j: (s - SERVO_ZERO[j] - TRIM[j]) * DEG for j, s in zip(JOINTS, servo)}
    q['gripper_joint'] = OPEN * min(max((servo[5] - GRIP_CLOSED) / (GRIP_OPEN - GRIP_CLOSED), 0.0), 1.0)
    return q


class RealArm(Node):

    def __init__(self):
        super().__init__('real_arm')
        self.q = {}
        self.create_subscription(JointState, 'joint_states', self.on_joints, 10)
        self.create_timer(PERIOD, self.send)

    def on_joints(self, msg):
        self.q.update(zip(msg.name, msg.position))

    def send(self):
        if all(j in self.q for j in JOINTS + ['gripper_joint']):
            print(servo_line(self.q), flush=True)


def trajectory(joints, q):
    return JointTrajectory(joint_names=joints,
                           points=[JointTrajectoryPoint(positions=[q[j] for j in joints], time_from_start=LAG)])


def listen():
    sys.stdin.reconfigure(errors='replace')
    rclpy.init()
    node = Node('remote_view')
    arm = node.create_publisher(JointTrajectory, 'arm_controller/joint_trajectory', 10)
    grip = node.create_publisher(JointTrajectory, 'gripper_controller/joint_trajectory', 10)
    try:
        for line in sys.stdin:
            q = servo_q(line)
            if q:
                arm.publish(trajectory(JOINTS, q))
                grip.publish(trajectory(['gripper_joint'], q))
            elif line.strip():
                node.get_logger().info(line.strip())
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def one_line(args):
    if len(args) not in (3, 4) or args[3:] not in ([], ['closed']):
        sys.exit('usage: real_arm.py [X Y Z [closed]] (mm) or real_arm.py listen')
    x, y, z = (float(a) / 1000 for a in args[:3])
    print(servo_line({**tcp_q(x, y, z), 'gripper_joint': CLOSED if args[3:] else OPEN}))


def main():
    if sys.argv[1:] == ['listen']:
        listen()
        return
    if len(sys.argv) > 1:
        one_line(sys.argv[1:])
        return
    rclpy.init()
    node = RealArm()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
