#!/usr/bin/env python3
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

from sim_check import OFFSET
from sort_cubes import CLOSED, DEG, OPEN, tcp_q

JOINTS = ['waist_joint', 'shoulder_joint', 'elbow_joint', 'wrist_roll_joint', 'wrist_pitch_joint']
SERVO_ZERO = {**OFFSET, 'wrist_roll_joint': 90}
TRIM = dict.fromkeys(JOINTS, 0.0)
GRIP_OPEN, GRIP_CLOSED = 90.0, 0.0
GRIP_AT = 0.6
PERIOD = 0.05


def servo_line(q):
    servo = [q[j] / DEG + SERVO_ZERO[j] + TRIM[j] for j in JOINTS]
    servo.append(GRIP_CLOSED if q['gripper_joint'] < GRIP_AT else GRIP_OPEN)
    return ' '.join(str(min(max(round(s * 10), 0), 1800)) for s in servo)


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


def one_line(args):
    if len(args) not in (3, 4) or args[3:] not in ([], ['closed']):
        sys.exit('usage: real_arm.py [X Y Z [closed]], in mm')
    x, y, z = (float(a) / 1000 for a in args[:3])
    print(servo_line({**tcp_q(x, y, z), 'gripper_joint': CLOSED if args[3:] else OPEN}))


def main():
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
