"""Integration test: REAL executables, REAL ROS 2 topics, closed loop, no Gazebo.

lite_sim_node (simulated robot + LiDAR)  <--/scan, /cmd_vel-->  obstacle_avoidance_node

The robot starts facing a box. The test observes the system from outside for RUN_SECONDS and asserts
that the controller drove the robot, triggered avoidance, never collided, and shut down cleanly.
"""
import math
import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from ar_interfaces.msg import ControllerStatus
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from nav_msgs.msg import Odometry
import pytest
import rclpy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Int32

RUN_SECONDS = 40.0
ROBOT_RADIUS = 0.25


@pytest.mark.launch_test
def generate_test_description():
    sim_params = os.path.join(get_package_share_directory('ar_sim_lite'), 'config', 'lite_sim.yaml')
    ctrl_params = os.path.join(get_package_share_directory('ar_controller'), 'config', 'controller.yaml')

    sim = launch_ros.actions.Node(
        package='ar_sim_lite', executable='lite_sim_node', name='lite_sim',
        parameters=[sim_params], output='screen')
    controller = launch_ros.actions.Node(
        package='ar_controller', executable='obstacle_avoidance_node', name='obstacle_avoidance',
        parameters=[ctrl_params], output='screen')

    return (
        launch.LaunchDescription([sim, controller, launch_testing.actions.ReadyToTest()]),
        {'sim': sim, 'controller': controller},
    )


class TestClosedLoop(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('closed_loop_probe')

    def tearDown(self):
        self.node.destroy_node()

    def test_robot_drives_avoids_obstacles_and_never_collides(self):
        start = time.monotonic()
        states = []          # (seconds since start, state_name)
        odom_xy = []
        min_range = [math.inf]
        collisions = []

        def on_status(msg):
            states.append((time.monotonic() - start, msg.state_name))

        def on_odom(msg):
            odom_xy.append((msg.pose.pose.position.x, msg.pose.pose.position.y))

        def on_scan(msg):
            for r in msg.ranges:
                if math.isfinite(r) and r >= msg.range_min:
                    min_range[0] = min(min_range[0], r)

        self.node.create_subscription(
            ControllerStatus, '/obstacle_avoidance/status', on_status, 10)
        self.node.create_subscription(Odometry, '/odom', on_odom, 10)
        self.node.create_subscription(LaserScan, '/scan', on_scan, 10)
        self.node.create_subscription(Int32, '/lite_sim/collisions', lambda m: collisions.append(m.data), 10)

        deadline = start + RUN_SECONDS
        while time.monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.1)

        # --- the system produced data at all
        self.assertGreater(len(states), 100, 'controller status topic is silent')
        self.assertGreater(len(odom_xy), 100, 'odometry topic is silent')
        self.assertTrue(collisions, 'collision counter topic is silent')

        # --- the robot moved
        path = sum(math.dist(a, b) for a, b in zip(odom_xy, odom_xy[1:]))
        self.assertGreater(path, 4.0, f'robot barely moved (path {path:.2f} m)')

        # --- avoidance happened and the controller did not sit in an error state
        names = {n for _, n in states}
        self.assertIn('CRUISING', names)
        self.assertIn('TURNING', names, 'robot started facing a box but never turned')
        late_errors = [n for t, n in states if t > 5.0 and n in ('NO_DATA', 'INVALID_DATA', 'BLOCKED')]
        self.assertEqual(late_errors, [], 'controller entered a stopped/error state during the run')

        # --- safety
        self.assertEqual(collisions[-1], 0, 'simulator reported collisions')
        self.assertGreater(min_range[0], ROBOT_RADIUS + 0.03,
                           f'robot got too close to an obstacle ({min_range[0]:.3f} m)')


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_processes_exit_cleanly(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
