"""Move the Panda's end effector to an XYZ target using MoveIt 2.

MoveIt's Python API (moveit_py) is not shipped as a binary for ROS 2 Humble,
so this node talks to the `move_group` node directly through its
`/move_action` action server (type moveit_msgs/action/MoveGroup). That is the
same interface RViz's MotionPlanning panel uses.

The goal is expressed as constraints rather than a joint configuration:
  * a position constraint: the end-effector link must end inside a small
    sphere centred on the target XYZ;
  * an optional orientation constraint: the gripper should point straight
    down at the table, which is what a pick-and-place task needs.
MoveIt then solves the inverse kinematics, plans a collision-free path and,
because plan_only is False, executes it on the arm's controllers.

Usage (with move_group already running):
  ros2 run panda_move_to_xyz move_to_xyz --ros-args -p x:=0.4 -p y:=0.1 -p z:=0.4
"""

import sys

import rclpy
from geometry_msgs.msg import Pose, Quaternion
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (BoundingVolume, Constraints, MoveItErrorCodes,
                             OrientationConstraint, PositionConstraint)
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionClient
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive

# Orientation of panda_link8 in the arm's "ready" pose: the gripper points
# down (180 degrees about X) and is turned -45 degrees about Z so the fingers
# line up with the robot's base axes.
GRIPPER_DOWN = Quaternion(x=0.92388, y=-0.38268, z=0.0, w=0.0)

# Readable names for the most common MoveIt error codes.
ERROR_NAMES = {
    value: name for name, value in vars(MoveItErrorCodes).items()
    if name.isupper() and isinstance(value, int)
}


class MoveToXYZ(Node):
    """Send one MoveGroup goal that moves the end effector to (x, y, z)."""

    def __init__(self):
        super().__init__('move_to_xyz')

        # Target position in metres, in the planning frame. Change these at
        # launch time with --ros-args -p x:=... rather than editing code.
        self.declare_number('x', 0.4)
        self.declare_number('y', 0.0)
        self.declare_number('z', 0.4)
        # Names from the Panda's MoveIt config (panda.srdf).
        self.declare_parameter('planning_group', 'panda_arm')
        self.declare_parameter('end_effector_link', 'panda_link8')
        self.declare_parameter('frame_id', 'panda_link0')
        # Keep the gripper pointing down. Set False to only constrain XYZ,
        # which makes more targets reachable.
        self.declare_parameter('constrain_orientation', True)
        # Radius of the sphere the end effector must reach (metres).
        self.declare_number('position_tolerance', 0.005)
        # Fractions of the joint limits; low values are gentle in simulation.
        self.declare_number('velocity_scaling', 0.2)
        self.declare_number('acceleration_scaling', 0.2)
        self.declare_number('planning_time', 5.0)

        self._client = ActionClient(self, MoveGroup, 'move_action')

    def declare_number(self, name, default):
        """Declare a float parameter that also accepts whole numbers.

        Humble fixes a parameter's type from its default, so -p y:=0 would be
        rejected as an integer. Dynamic typing lets it through, and
        build_goal() turns every number into a float.
        """
        self.declare_parameter(
            name, default, ParameterDescriptor(dynamic_typing=True))

    def p(self, name):
        """Shorthand for reading a parameter's value."""
        return self.get_parameter(name).value

    def build_goal(self):
        """Turn the parameters into a MoveGroup goal message."""
        frame = self.p('frame_id')
        link = self.p('end_effector_link')

        # Position constraint: the link origin must end up inside a small
        # sphere around the target. MoveIt needs a region, not an exact point.
        sphere = SolidPrimitive(
            type=SolidPrimitive.SPHERE,
            dimensions=[float(self.p('position_tolerance'))])
        centre = Pose()
        centre.position.x = float(self.p('x'))
        centre.position.y = float(self.p('y'))
        centre.position.z = float(self.p('z'))
        centre.orientation.w = 1.0

        position = PositionConstraint()
        position.header.frame_id = frame
        position.link_name = link
        position.constraint_region = BoundingVolume(
            primitives=[sphere], primitive_poses=[centre])
        position.weight = 1.0

        constraints = Constraints(name='move_to_xyz',
                                  position_constraints=[position])

        if self.p('constrain_orientation'):
            orientation = OrientationConstraint()
            orientation.header.frame_id = frame
            orientation.link_name = link
            orientation.orientation = GRIPPER_DOWN
            # Allowed error about each axis in radians. Z (rotation about
            # the gripper's own axis) is loose: for picking a cube any yaw
            # works, and it gives the IK solver more freedom.
            orientation.absolute_x_axis_tolerance = 0.05
            orientation.absolute_y_axis_tolerance = 0.05
            orientation.absolute_z_axis_tolerance = 3.14
            orientation.weight = 1.0
            constraints.orientation_constraints = [orientation]

        goal = MoveGroup.Goal()
        req = goal.request
        req.group_name = self.p('planning_group')
        req.goal_constraints = [constraints]
        req.num_planning_attempts = 5
        req.allowed_planning_time = float(self.p('planning_time'))
        req.max_velocity_scaling_factor = float(self.p('velocity_scaling'))
        req.max_acceleration_scaling_factor = float(
            self.p('acceleration_scaling'))
        # An empty start state with is_diff=True means "start from wherever
        # the robot is now", which move_group reads from /joint_states.
        req.start_state.is_diff = True

        # Plan and then execute; plan_only=True would only preview in RViz.
        goal.planning_options.plan_only = False
        goal.planning_options.replan = True
        goal.planning_options.replan_attempts = 2
        return goal

    def run(self):
        """Send the goal and block until MoveIt reports a result.

        Returns True on success so main() can set the process exit code.
        """
        self.get_logger().info('Waiting for the move_group action server...')
        if not self._client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error(
                'move_action server not available. Is move_group running?')
            return False

        goal = self.build_goal()
        self.get_logger().info(
            f'Moving {self.p("end_effector_link")} to '
            f'({self.p("x")}, {self.p("y")}, {self.p("z")}) '
            f'in frame {self.p("frame_id")}')

        # Send the goal, then wait for the server to accept or reject it.
        send_future = self._client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        handle = send_future.result()
        if handle is None or not handle.accepted:
            self.get_logger().error('Goal was rejected by move_group.')
            return False

        # Wait for planning and execution to finish.
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        code = result_future.result().result.error_code.val

        if code == MoveItErrorCodes.SUCCESS:
            self.get_logger().info('Target reached.')
            return True
        self.get_logger().error(
            f'MoveIt failed: {ERROR_NAMES.get(code, "UNKNOWN")} ({code})')
        return False


def main(args=None):
    rclpy.init(args=args)
    node = MoveToXYZ()
    try:
        ok = node.run()
    except KeyboardInterrupt:
        ok = False
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
