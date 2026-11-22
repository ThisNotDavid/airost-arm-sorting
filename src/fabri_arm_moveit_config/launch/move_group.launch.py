"""MoveIt's move_group for the arm in Gazebo, plus RViz with the MotionPlanning panel.

Start the simulation first: ros2 launch fabri_arm_description sim.launch.py
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    description = get_package_share_directory('fabri_arm_description')
    share = get_package_share_directory('fabri_arm_moveit_config')
    # Same URDF as the simulation, with the meshes when they are installed
    have_meshes = os.path.exists(os.path.join(description, 'meshes', 'base_link.stl'))

    config = (
        MoveItConfigsBuilder('fabri_arm', package_name='fabri_arm_moveit_config')
        .robot_description(file_path=os.path.join(description, 'urdf', 'arm.urdf.xacro'),
                           mappings={'sim': 'true', 'use_meshes': str(have_meshes).lower()})
        .robot_description_semantic(file_path='config/fabri_arm.srdf')
        .robot_description_kinematics(file_path='config/kinematics.yaml')
        .joint_limits(file_path='config/joint_limits.yaml')
        .trajectory_execution(file_path='config/moveit_controllers.yaml')
        .planning_pipelines(pipelines=['ompl'])
        .to_moveit_configs()
    )

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Open RViz'),
        Node(
            package='moveit_ros_move_group',
            executable='move_group',
            output='screen',
            parameters=[config.to_dict(), {'use_sim_time': True}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(share, 'rviz', 'moveit.rviz')],
            parameters=[config.robot_description, config.robot_description_semantic,
                        config.robot_description_kinematics, config.planning_pipelines,
                        config.joint_limits, {'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
