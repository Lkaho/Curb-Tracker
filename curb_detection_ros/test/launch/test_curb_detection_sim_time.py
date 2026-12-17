"""
Simulation time of the curb_detection node started by the installed launch file.

With use_sim_time:=true the detection timer runs on the time of /clock, as the
timer of the former ROS1 node did (port plan H20, P8): without /clock it does
not fire, and the output stamps are simulation times. The synthetic_inputs
fixture also uses the simulation time; the test publishes /clock. After
shutdown, curb_detection and the fixture must exit with code 0. The exit code
of static_transform_publisher is not checked: it only provides the transform,
and the tf2_ros helper has been seen to exit with SIGSEGV after its SIGINT
handler on Humble; its exit code says nothing about the processes under test.
"""

import os
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from rclpy.clock import Clock as RclpyClock
from rclpy.clock import ClockType
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2

# First /clock time [s] and the step of /clock per 50 ms of wall time [ns].
CLOCK_START_SEC = 100
CLOCK_STEP_NS = 50_000_000
CLOCK_PERIOD = 0.05
# Executables whose exit code must be 0: the node and the fixture.
UNDER_TEST_EXECUTABLES = ['curb_detection', 'curb_detection_synthetic_inputs']


@pytest.mark.launch_test
def generate_test_description():
    curb_detection = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('curb_detection_ros'), 'launch',
            'curb_detection.launch.py')),
        launch_arguments={
            'use_sim_time': 'true',
            'config': LaunchConfiguration('test_config'),
            'odom_topic': '/simtime/odom',
            'elevation_map_topic': '/simtime/elevation_map',
            'tracking_path_topic': '/simtime/tracking_path',
        }.items())
    static_tf = Node(
        package='tf2_ros', executable='static_transform_publisher', output='screen',
        arguments=['--frame-id', 'map', '--child-frame-id', 'base_link'])
    fixture = ExecuteProcess(
        cmd=[LaunchConfiguration('fixture_exe'), '--ros-args',
             '-p', 'use_sim_time:=true',
             '-p', 'map_topic:=/simtime/elevation_map',
             '-p', 'odom_topic:=/simtime/odom'],
        output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('fixture_exe', description='synthetic_inputs fixture executable'),
        DeclareLaunchArgument('test_config', description='parameter file of the node'),
        static_tf,
        fixture,
        curb_detection,
        launch_testing.actions.ReadyToTest(),
    ]), {'static_tf': static_tf}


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


class TestCurbDetectionSimTime(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        # No arguments: the command line of the launch test holds its launch
        # arguments, which rcl would parse as (deprecated) remapping rules.
        rclpy.init(args=[])
        cls.node = rclpy.create_node('curb_detection_sim_time_test')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_detection_follows_clock(self):
        node = self.node
        stamps = []
        node.create_subscription(
            PointCloud2, '/simtime/tracking_path', lambda msg: stamps.append(msg.header.stamp),
            QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                       durability=DurabilityPolicy.VOLATILE))

        # 0. Precondition: the node and the fixture are connected and the test
        # sees the output publisher, so that the silence of phase 1 means
        # something.
        self.assertTrue(spin_until(
            node,
            lambda: (node.count_publishers('/simtime/tracking_path') >= 1
                     and node.count_publishers('/simtime/elevation_map') >= 1
                     and node.count_subscribers('/simtime/elevation_map') >= 1),
            30.0), 'the node and the fixture were not connected within 30 s')

        # 1. Without /clock the simulation time stays 0 and the timer never fires.
        spin_for(node, 3.0)
        self.assertEqual(stamps, [], 'output without /clock')

        # 2. /clock from 100 s, 50 ms per 50 ms of wall time. Maps published
        # before /clock carry stamp 0, so the first output may have stamp 0;
        # an output with a stamp of at least 100 s must follow.
        clock_pub = node.create_publisher(Clock, '/clock', 10)
        clock_ns = [CLOCK_START_SEC * 1_000_000_000]

        def publish_clock():
            msg = Clock()
            msg.clock.sec = clock_ns[0] // 1_000_000_000
            msg.clock.nanosec = clock_ns[0] % 1_000_000_000
            clock_pub.publish(msg)
            clock_ns[0] += CLOCK_STEP_NS

        publish_clock()
        clock_timer = node.create_timer(CLOCK_PERIOD, publish_clock,
                                        clock=RclpyClock(clock_type=ClockType.STEADY_TIME))
        try:
            self.assertTrue(spin_until(
                node, lambda: any(stamp.sec >= CLOCK_START_SEC for stamp in stamps), 30.0),
                'no output stamped with the simulation time within 30 s: {}'.format(stamps))
        finally:
            node.destroy_timer(clock_timer)

        # Every stamp is a simulation time, none is a wall time (about 1.7e9 s).
        for stamp in stamps:
            self.assertLess(stamp.sec, 1_000_000, 'wall time stamp {}'.format(stamp))


@launch_testing.post_shutdown_test()
class TestCurbDetectionSimTimeShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info, static_tf):
        # Exit code 0 for the processes under test only. static_transform_publisher
        # only provides map -> base_link: the tf2_ros helper has been seen to exit
        # with SIGSEGV after its SIGINT handler on Humble; its exit code says
        # nothing about the processes under test. The action object identifies
        # it, so no process name has to be matched.
        under_test = [process for process in proc_info.processes() if process is not static_tf]
        # launch names a process '<executable>-<n>'. The expected list keeps
        # the check from passing when a process is missing.
        self.assertCountEqual(
            [process.process_details['name'].rsplit('-', 1)[0] for process in under_test],
            UNDER_TEST_EXECUTABLES)
        for process in under_test:
            launch_testing.asserts.assertExitCodes(proc_info, process=process)
