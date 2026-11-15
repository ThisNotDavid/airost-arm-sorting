"""Run the arm in Gazebo Classic with servo-like effort controllers."""
import os
import re

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('fabri_arm_description')

    # The STLs are git-ignored (CAD licence), so a fresh clone has none and gets the simple shapes.
    have_meshes = os.path.exists(os.path.join(share, 'meshes', 'base_link.stl'))

    def robot_state_publisher(context):
        urdf = xacro.process_file(
            os.path.join(share, 'urdf', 'arm.urdf.xacro'),
            mappings={'sim': 'true', 'use_meshes': LaunchConfiguration('use_meshes').perform(context)},
        ).toxml()
        # gazebo_ros2_control 0.4 hands the URDF to its controller manager as a command-line
        # parameter, which is parsed as YAML. Comments containing ': ' break that, so drop them.
        urdf = re.sub(r'<!--.*?-->', '', urdf, flags=re.S)
        return [Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': urdf, 'use_sim_time': True}],
        )]

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')),
        launch_arguments={
            'world': os.path.join(share, 'worlds', 'arm_test.world'),
            'gui': LaunchConfiguration('gui'),
        }.items(),
    )

    spawn = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'fabri_arm'],
        output='screen',
    )

    def spawner(controller):
        return Node(
            package='controller_manager',
            executable='spawner',
            arguments=[controller, '--controller-manager-timeout', '60'],
            output='screen',
        )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window'),
        DeclareLaunchArgument(
            'use_meshes',
            default_value=str(have_meshes).lower(),
            description='Use the Fusion 360 STLs (true) or simple shapes (false)',
        ),
        gazebo,
        OpaqueFunction(function=robot_state_publisher),
        spawn,
        RegisterEventHandler(OnProcessExit(
            target_action=spawn,
            on_exit=[spawner('joint_state_broadcaster'),
                     spawner('arm_controller'),
                     spawner('gripper_controller')],
        )),
    ])
