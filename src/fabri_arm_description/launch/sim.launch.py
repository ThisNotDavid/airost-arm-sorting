"""Run the arm in Gazebo (gz-sim) with servo-like effort controllers."""
import os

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
        return [Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': urdf, 'use_sim_time': True}],
        )]

    def gazebo(context):
        world = os.path.join(share, 'worlds', LaunchConfiguration('world').perform(context) + '.world')
        # -r starts running. Headless runs only the server, and cameras still render through EGL.
        headless = LaunchConfiguration('gui').perform(context) == 'false'
        gz_args = f'-r -v 2 {"-s --headless-rendering " if headless else ""}{world}'
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items(),
        )]

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'fabri_arm'],
        output='screen',
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
                   # the sort world's overhead camera
                   '/overhead_camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image',
                   '/overhead_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo'],
        parameters=[{'use_sim_time': True}],
    )

    def spawner(controller):
        return Node(
            package='controller_manager',
            executable='spawner',
            # Lyrical's controllers don't read their parameters from the plugin's file, so pass it
            arguments=[controller, '--controller-manager-timeout', '60', '--param-file',
                       os.path.join(share, 'config', 'controllers.yaml')],
            output='screen',
        )

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Open the Gazebo window'),
        DeclareLaunchArgument('world', default_value='arm_test', description='worlds/<world>.world'),
        DeclareLaunchArgument(
            'use_meshes',
            default_value=str(have_meshes).lower(),
            description='Use the Fusion 360 STLs (true) or simple shapes (false)',
        ),
        OpaqueFunction(function=gazebo),
        OpaqueFunction(function=robot_state_publisher),
        bridge,
        spawn,
        RegisterEventHandler(OnProcessExit(
            target_action=spawn,
            on_exit=[spawner('joint_state_broadcaster'),
                     spawner('arm_controller'),
                     spawner('gripper_controller')],
        )),
    ])
