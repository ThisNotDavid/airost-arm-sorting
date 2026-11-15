"""Show the arm in RViz with a slider for each joint."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('fabri_arm_description')

    # The STLs are git-ignored (CAD licence), so a fresh clone has none and gets the simple shapes.
    have_meshes = os.path.exists(os.path.join(share, 'meshes', 'base_link.stl'))

    robot_description = ParameterValue(
        Command([
            'xacro ', os.path.join(share, 'urdf', 'arm.urdf.xacro'),
            ' use_meshes:=', LaunchConfiguration('use_meshes'),
        ]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_meshes',
            default_value=str(have_meshes).lower(),
            description='Show the Fusion 360 STLs (true) or simple shapes (false)',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(share, 'rviz', 'display.rviz')],
        ),
    ])
