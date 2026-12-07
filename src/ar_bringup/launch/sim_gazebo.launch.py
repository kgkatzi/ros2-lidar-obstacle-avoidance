"""Gazebo Fortress simulation + ros_gz bridges + robot_state_publisher + controller (+ RViz2).

Arguments:
  gui:=true|false                 Gazebo GUI (false -> server only, "-s")
  headless_rendering:=true|false  EGL rendering without an X display (only meaningful with gui:=false)
  rviz:=true|false                RViz2
  controller:=true|false          obstacle avoidance node (false -> drive manually via /cmd_vel)
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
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


def _gazebo(context, *args, **kwargs):
    world = os.path.join(share('ar_bringup'), 'worlds', 'obstacle_world.sdf')
    gui = LaunchConfiguration('gui').perform(context).lower() == 'true'
    headless = LaunchConfiguration('headless_rendering').perform(context).lower() == 'true'
    gz_args = '-r -v 2 '
    if not gui:
        gz_args += '-s '
    if headless:
        gz_args += '--headless-rendering '
    gz_args += world
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(share('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items())]


def generate_launch_description():
    config = os.path.join(share('ar_bringup'), 'config')

    sensor_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='sensor_bridge',
        output='screen', parameters=[{'config_file': os.path.join(config, 'bridge_sensors.yaml')}])
    command_bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='command_bridge',
        output='screen', parameters=[{'config_file': os.path.join(config, 'bridge_commands.yaml')}])

    # Fallback: if Gazebo ignores <ignition_frame_id> the scan arrives in Gazebo's default scoped
    # frame name. An identity transform makes it resolvable either way (harmless leaf otherwise).
    scan_frame_alias = Node(
        package='tf2_ros', executable='static_transform_publisher', name='scan_frame_alias',
        arguments=['--frame-id', 'lidar_link', '--child-frame-id', 'ar_robot/base_link/lidar'],
        parameters=[{'use_sim_time': True}])

    controller = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(share('ar_controller'), 'launch', 'controller.launch.py')),
        launch_arguments={'use_sim_time': 'true'}.items(),
        condition=IfCondition(LaunchConfiguration('controller')))

    return LaunchDescription(common_arguments() + [
        DeclareLaunchArgument('gui', default_value='true', description='Show the Gazebo GUI'),
        DeclareLaunchArgument(
            'headless_rendering', default_value='false',
            description='Use EGL headless rendering (with gui:=false)'),
        OpaqueFunction(function=_gazebo),
        sensor_bridge,
        command_bridge,
        robot_state_publisher(True),
        scan_frame_alias,
        controller,
        rviz_node(True),
    ])
