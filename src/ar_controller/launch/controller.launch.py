"""Start only the obstacle avoidance controller (works with any simulator or a real robot)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('ar_controller'), 'config', 'controller.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use /clock (true for Gazebo)'),
        DeclareLaunchArgument(
            'params_file', default_value=default_params,
            description='YAML file with the controller parameters'),
        Node(
            package='ar_controller',
            executable='obstacle_avoidance_node',
            name='obstacle_avoidance',
            output='screen',
            parameters=[
                LaunchConfiguration('params_file'),
                {'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool)},
            ],
        ),
    ])
