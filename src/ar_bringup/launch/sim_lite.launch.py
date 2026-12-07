"""Gazebo-free simulation: lite_sim + robot_state_publisher + controller (+ RViz2).

Same ROS interface as the Gazebo setup, needs no GPU/rendering. Useful for quick demos, CI and for
isolating problems (if this works but Gazebo does not, the controller and the ROS wiring are fine).
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from ament_index_python.packages import get_package_share_directory


def share(package):
    return get_package_share_directory(package)


def robot_state_publisher(use_sim_time):
    """TF for all fixed/continuous joints of the URDF (base_link -> wheels, lidar_link)."""
    with open(os.path.join(share('ar_bringup'), 'urdf', 'ar_robot.urdf')) as f:
        description = f.read()
    return Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': description, 'use_sim_time': use_sim_time}],
    )


def rviz_node(use_sim_time):
    return Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', os.path.join(share('ar_bringup'), 'config', 'rviz', 'ar.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )


def common_arguments():
    return [
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz2'),
        DeclareLaunchArgument(
            'controller', default_value='true',
            description='Start the obstacle avoidance controller'),
    ]


def generate_launch_description():
    sim = Node(
        package='ar_sim_lite', executable='lite_sim_node', name='lite_sim', output='screen',
        parameters=[os.path.join(share('ar_sim_lite'), 'config', 'lite_sim.yaml')])

    controller = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(share('ar_controller'), 'launch', 'controller.launch.py')),
        launch_arguments={'use_sim_time': 'false'}.items(),
        condition=IfCondition(LaunchConfiguration('controller')))

    return LaunchDescription(common_arguments() + [
        sim,
        robot_state_publisher(False),
        controller,
        rviz_node(False),
    ])
