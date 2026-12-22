"""
Smoke test of the installed run_mpc.launch.py (port plan 10.3, H33).

It replaces the former ROS1 smoke test and keeps its assertions. The launch
file starts MPCC with the example configuration, map_frame_id smoke_map and the
topics remapped to /smoke/...; the test publishes odometry at 50 Hz and a
straight path at 2 Hz and checks:
  - the first /smoke/cmd_vel command within 15 s, then 45 to 75 commands in
    the next 3 s (20 Hz +- 25 %);
  - every command is finite and linear.x >= initial_velocity of the example
    model.json;
  - nothing is published on /cmd_vel (no test publishes there either, H34);
  - the frame of every reference, predict_path and project_state marker;
  - the node name set by the launch file, and the exit codes.
"""

import math
import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.clock import Clock as RclpyClock
from rclpy.clock import ClockType
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from visualization_msgs.msg import Marker

FRAME = 'smoke_map'
# initial_velocity of config/example/model.json [m/s]; the command never drops
# below it (former mpc plan P3).
INITIAL_VELOCITY = 0.3
MARKER_TOPICS = ('/reference', '/predict_path', '/project_state')
# Input periods [s] (50 Hz odometry, 2 Hz path).
ODOM_PERIOD = 0.02
PATH_PERIOD = 0.5


@pytest.mark.launch_test
def generate_test_description():
    run_mpc = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('mpc_controller'), 'launch', 'run_mpc.launch.py')),
        launch_arguments={
            'config_file': LaunchConfiguration('example_config'),
            'map_frame_id': FRAME,
            'cmd_topic': '/smoke/cmd_vel',
            'odom_topic': '/smoke/odom',
            'traj_topic': '/smoke/tracking_path',
        }.items())
    return LaunchDescription([
        DeclareLaunchArgument('example_config',
                              description='config/example/config.json of the source tree'),
        run_mpc,
        launch_testing.actions.ReadyToTest(),
    ])


def reliable_volatile(depth):
    return QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.VOLATILE)


def make_odometry(frame_id):
    """Robot at (0, -0.8) heading along +x: 0.8 m to the right of the path."""
    odom = Odometry()
    odom.header.frame_id = frame_id
    odom.pose.pose.position.x = 0.0
    odom.pose.pose.position.y = -0.8
    odom.pose.pose.position.z = 0.0
    odom.pose.pose.orientation.w = 1.0
    return odom


def make_path(frame_id):
    """Straight path y = 0, x = -2 ... 10 every 0.05 m (x/y/z FLOAT32, point_step 12)."""
    points = [(-2.0 + 0.05 * i, 0.0, 0.0) for i in range(241)]
    return create_cloud_xyz32(Header(frame_id=frame_id), points)


class InputPublisher:
    """Odometry at 50 Hz and the path at 2 Hz, from timers on the steady clock."""

    def __init__(self, node, odom_topic, path_topic, frame_id):
        self._node = node
        self._odom_pub = node.create_publisher(Odometry, odom_topic, reliable_volatile(10))
        self._path_pub = node.create_publisher(PointCloud2, path_topic, reliable_volatile(10))
        self._odom = make_odometry(frame_id)
        self._path = make_path(frame_id)
        self._timers = []

    def matched(self):
        """Whether the node under test subscribes to both inputs."""
        return (self._odom_pub.get_subscription_count() >= 1
                and self._path_pub.get_subscription_count() >= 1)

    def start(self):
        self._publish_odometry()
        self._publish_path()
        steady = RclpyClock(clock_type=ClockType.STEADY_TIME)
        self._timers = [
            self._node.create_timer(ODOM_PERIOD, self._publish_odometry, clock=steady),
            self._node.create_timer(PATH_PERIOD, self._publish_path, clock=steady),
        ]

    def stop(self):
        for timer in self._timers:
            self._node.destroy_timer(timer)
        self._timers = []

    def _publish_odometry(self):
        self._odom.header.stamp = self._node.get_clock().now().to_msg()
        self._odom_pub.publish(self._odom)

    def _publish_path(self):
        self._path.header.stamp = self._node.get_clock().now().to_msg()
        self._path_pub.publish(self._path)


def spin_until(node, condition, timeout):
    """Spin until condition() is true; return False after timeout seconds of wall time."""
    deadline = time.monotonic() + timeout
    while not condition():
        if time.monotonic() >= deadline:
            return False
        rclpy.spin_once(node, timeout_sec=0.1)
    return True


def spin_for(node, duration):
    """Spin for duration seconds of wall time (for negative checks and rate windows only)."""
    deadline = time.monotonic() + duration
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)


class TestRunMpcLaunch(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        # No arguments: the command line of the launch test holds its launch
        # arguments, which rcl would parse as (deprecated) remapping rules.
        rclpy.init(args=[])
        cls.node = rclpy.create_node('run_mpc_launch_test')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_commands_and_markers(self):
        node = self.node
        commands = []
        default_commands = []
        markers = {topic: [] for topic in MARKER_TOPICS}
        node.create_subscription(Twist, '/smoke/cmd_vel', commands.append,
                                 reliable_volatile(100))
        # The output is remapped, so nothing may arrive under the default name.
        node.create_subscription(Twist, '/cmd_vel', default_commands.append,
                                 reliable_volatile(100))
        for topic, received in markers.items():
            node.create_subscription(Marker, topic, received.append, reliable_volatile(100))
        inputs = InputPublisher(node, '/smoke/odom', '/smoke/tracking_path', FRAME)

        # 0. Precondition: the node subscribes to the inputs and publishes the
        # outputs.
        self.assertTrue(spin_until(
            node,
            lambda: (inputs.matched()
                     and node.count_publishers('/smoke/cmd_vel') >= 1
                     and all(node.count_publishers(topic) >= 1 for topic in MARKER_TOPICS)),
            30.0), 'the node did not connect to the test topics within 30 s')

        inputs.start()
        try:
            # 1. First command within 15 s.
            start = time.monotonic()
            self.assertTrue(spin_until(node, lambda: commands, 15.0),
                            'no command on /smoke/cmd_vel within 15 s')
            first_delay = time.monotonic() - start

            # 2. Command rate over the next 3 s (20 Hz +- 25 %).
            count_before = len(commands)
            spin_for(node, 3.0)
            in_window = len(commands) - count_before
        finally:
            inputs.stop()
        # The measured rate, as the former test recorded it in its result file.
        node.get_logger().info(
            'first command after {:.2f} s; {} commands in 3 s'.format(first_delay, in_window))
        self.assertGreaterEqual(in_window, 45)
        self.assertLessEqual(in_window, 75)

        for i, cmd in enumerate(commands):
            self.assertTrue(math.isfinite(cmd.linear.x), 'command {}: {}'.format(i, cmd))
            self.assertTrue(math.isfinite(cmd.angular.z), 'command {}: {}'.format(i, cmd))
            self.assertGreaterEqual(cmd.linear.x, INITIAL_VELOCITY - 1e-9,
                                    'command {}: {}'.format(i, cmd))
        self.assertEqual(len(default_commands), 0, '/cmd_vel is remapped to /smoke/cmd_vel')
        self.assertEqual(node.count_publishers('/cmd_vel'), 0)
        for topic, received in markers.items():
            self.assertGreaterEqual(len(received), 1, 'no marker on ' + topic)
            for marker in received:
                self.assertEqual(marker.header.frame_id, FRAME, 'marker on ' + topic)

    def test_node_name(self):
        # The launch file names the node mpc_controller_node (port plan 4.4).
        self.assertTrue(spin_until(
            self.node,
            lambda: ('mpc_controller_node', '/') in self.node.get_node_names_and_namespaces(),
            30.0), self.node.get_node_names_and_namespaces())


@launch_testing.post_shutdown_test()
class TestRunMpcLaunchShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
