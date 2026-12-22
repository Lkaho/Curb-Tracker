"""
Simulation time of MPCC started by the installed run_mpc.launch.py.

With use_sim_time:=true the 0.05 s command timer runs on the time of /clock, as
the timer of the former ROS1 node did (port plan H20, P8). The test node itself
uses the system time; it publishes odometry and the path during both phases:
  1. without /clock for 3 s: no command and no project_state marker, although
     the node processes the path (it draws the reference marker), so the
     silence can only come from the ROS-time timer;
  2. with /clock from 100 s, advancing 10 ms per 10 ms of wall time: at least
     10 commands and one project_state marker within 10 s, every
     project_state stamped with the simulation time (H27).
"""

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
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from visualization_msgs.msg import Marker

# Default map_frame_id of the launch file; also the frame of the inputs.
FRAME = 'odom'
# Input periods [s] (50 Hz odometry, 2 Hz path).
ODOM_PERIOD = 0.02
PATH_PERIOD = 0.5
# First /clock time [s] and the step of /clock per 10 ms of wall time [ns].
CLOCK_START_SEC = 100
CLOCK_STEP_NS = 10_000_000
CLOCK_PERIOD = 0.01


@pytest.mark.launch_test
def generate_test_description():
    run_mpc = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('mpc_controller'), 'launch', 'run_mpc.launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'config_file': LaunchConfiguration('example_config'),
            'odom_topic': '/simtime/odom',
            'traj_topic': '/simtime/tracking_path',
            'cmd_topic': '/simtime/cmd_vel',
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
    """Spin for duration seconds of wall time (for negative checks only)."""
    deadline = time.monotonic() + duration
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)


class TestMpcSimTime(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        # No arguments: the command line of the launch test holds its launch
        # arguments, which rcl would parse as (deprecated) remapping rules.
        rclpy.init(args=[])
        cls.node = rclpy.create_node('mpc_sim_time_test')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_commands_follow_clock(self):
        node = self.node
        commands = []
        states = []
        references = []
        node.create_subscription(Twist, '/simtime/cmd_vel', commands.append,
                                 reliable_volatile(100))
        node.create_subscription(Marker, '/project_state', states.append, reliable_volatile(100))
        node.create_subscription(Marker, '/reference', references.append, reliable_volatile(100))
        inputs = InputPublisher(node, '/simtime/odom', '/simtime/tracking_path', FRAME)

        # 0. Precondition: the node subscribes to the inputs and to /clock
        # (use_sim_time is set) and publishes the outputs, so that the silence
        # of phase 1 means something.
        self.assertTrue(spin_until(
            node,
            lambda: (inputs.matched()
                     and node.count_subscribers('/clock') >= 1
                     and node.count_publishers('/simtime/cmd_vel') >= 1
                     and node.count_publishers('/project_state') >= 1
                     and node.count_publishers('/reference') >= 1),
            30.0), 'the node did not connect to the test topics within 30 s')

        inputs.start()
        clock_timer = None
        try:
            # 1. Without /clock the simulation time stays 0 and the timer never
            # fires, while the path callback runs.
            spin_for(node, 3.0)
            self.assertEqual(len(commands), 0, 'commands without /clock')
            self.assertEqual(len(states), 0, 'project_state markers without /clock')
            self.assertGreaterEqual(len(references), 1, 'the node did not process the path')

            # 2. /clock from 100 s, 10 ms per 10 ms of wall time.
            clock_pub = node.create_publisher(Clock, '/clock', reliable_volatile(10))
            clock_ns = [CLOCK_START_SEC * 1_000_000_000]

            def publish_clock():
                msg = Clock()
                msg.clock.sec = clock_ns[0] // 1_000_000_000
                msg.clock.nanosec = clock_ns[0] % 1_000_000_000
                clock_pub.publish(msg)
                clock_ns[0] += CLOCK_STEP_NS

            publish_clock()
            clock_timer = node.create_timer(
                CLOCK_PERIOD, publish_clock, clock=RclpyClock(clock_type=ClockType.STEADY_TIME))
            self.assertTrue(spin_until(node, lambda: len(commands) >= 10 and states, 10.0),
                            'with /clock within 10 s: {} commands, {} project_state markers'
                            .format(len(commands), len(states)))
        finally:
            if clock_timer is not None:
                node.destroy_timer(clock_timer)
            inputs.stop()

        # project_state is stamped with node.now(): a simulation time, never a
        # wall time (about 1.7e9 s).
        for state in states:
            self.assertGreaterEqual(state.header.stamp.sec, CLOCK_START_SEC, state.header)
            self.assertLess(state.header.stamp.sec, 1_000_000, state.header)


@launch_testing.post_shutdown_test()
class TestMpcSimTimeShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
