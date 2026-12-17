"""
Smoke test of the installed curb_detection.launch.py (port plan 10.2).

The launch file starts the curb_detection node with the test parameters and
its topics remapped to /test/...; a static transform map -> base_link and the
synthetic_inputs fixture provide its inputs. The test checks the first
/test/tracking_path message, that nothing is published under the default name
/tracking_path, that the node has the name of the launch file, the exit codes,
and that no process logged the errors of the TF lookup overload that must not
be used (port plan H22). After shutdown, curb_detection and the fixture must
exit with code 0. The exit code of static_transform_publisher is not checked:
it only provides the transform, and the tf2_ros helper has been seen to exit
with SIGSEGV after its SIGINT handler on Humble; its exit code says nothing
about the processes under test.
"""

import os
import struct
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
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs.msg import PointField

# y of the curb cells of the synthetic map (kCurbY in test/node/synthetic_map.h).
CURB_Y = 1.05
# Executables whose exit code must be 0: the node and the fixture.
UNDER_TEST_EXECUTABLES = ['curb_detection', 'curb_detection_synthetic_inputs']


@pytest.mark.launch_test
def generate_test_description():
    curb_detection = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('curb_detection_ros'), 'launch',
            'curb_detection.launch.py')),
        launch_arguments={
            'config': LaunchConfiguration('test_config'),
            'odom_topic': '/test/odom',
            'elevation_map_topic': '/test/elevation_map',
            'tracking_path_topic': '/test/tracking_path',
        }.items())
    static_tf = Node(
        package='tf2_ros', executable='static_transform_publisher', output='screen',
        arguments=['--frame-id', 'map', '--child-frame-id', 'base_link'])
    fixture = ExecuteProcess(
        cmd=[LaunchConfiguration('fixture_exe'), '--ros-args',
             '-p', 'map_topic:=/test/elevation_map',
             '-p', 'odom_topic:=/test/odom'],
        output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('fixture_exe', description='synthetic_inputs fixture executable'),
        DeclareLaunchArgument('test_config', description='parameter file of the node'),
        static_tf,
        fixture,
        curb_detection,
        launch_testing.actions.ReadyToTest(),
    ]), {'static_tf': static_tf}


def reliable_volatile():
    return QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.VOLATILE)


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


def xyz_points(msg):
    """Return the (x, y, z) tuples of a little-endian PointCloud2 with x/y/z at 0/4/8."""
    assert not msg.is_bigendian
    return [struct.unpack_from('<fff', msg.data, i * msg.point_step)
            for i in range(msg.width * msg.height)]


class TestCurbDetectionLaunch(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        # No arguments: the command line of the launch test holds its launch
        # arguments, which rcl would parse as (deprecated) remapping rules.
        rclpy.init(args=[])
        cls.node = rclpy.create_node('curb_detection_launch_test')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def test_node_name(self):
        # The launch file names the node curb_detection (port plan 4.4).
        self.assertTrue(spin_until(
            self.node,
            lambda: ('curb_detection', '/') in self.node.get_node_names_and_namespaces(),
            30.0), self.node.get_node_names_and_namespaces())

    def test_tracking_path(self):
        paths = []
        default_paths = []
        self.node.create_subscription(
            PointCloud2, '/test/tracking_path', paths.append, reliable_volatile())
        # The output is remapped, so nothing may arrive under the default name.
        self.node.create_subscription(
            PointCloud2, '/tracking_path', default_paths.append, reliable_volatile())

        self.assertTrue(spin_until(self.node, lambda: paths, 30.0),
                        'no message on /test/tracking_path within 30 s')
        path = paths[0]
        self.assertEqual(path.header.frame_id, 'map')
        # Layout of pcl::toROSMsg(pcl::PointCloud<pcl::PointXYZ>) (port plan H24).
        self.assertEqual(path.height, 1)
        self.assertEqual(path.point_step, 16)
        self.assertEqual([(f.name, f.datatype, f.offset) for f in path.fields],
                         [('x', PointField.FLOAT32, 0), ('y', PointField.FLOAT32, 4),
                          ('z', PointField.FLOAT32, 8)])
        points = xyz_points(path)
        self.assertGreaterEqual(len(points), 10)
        for i, (_, y, _) in enumerate(points):
            self.assertLessEqual(abs(y - CURB_Y), 0.05, 'point {}: y = {}'.format(i, y))
        for i in range(1, len(points)):
            self.assertAlmostEqual(points[i][0] - points[i - 1][0], 0.2, delta=1e-3,
                                   msg='step to point {}'.format(i))

        # Negative check over a fixed window after the first output.
        spin_for(self.node, 1.0)
        self.assertEqual(len(default_paths), 0)
        self.assertEqual(self.node.count_publishers('/tracking_path'), 0)


@launch_testing.post_shutdown_test()
class TestCurbDetectionLaunchShutdown(unittest.TestCase):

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

    def test_no_tf2_buffer_errors(self, proc_output):
        # H22: the TF lookup must use the tf2::BufferCore overload, which logs
        # nothing; the tf2_ros::Buffer overload with rclcpp::Time logs these
        # errors on every call.
        for output in proc_output:
            text = output.text.decode(errors='replace')
            for forbidden in ('[tf2_buffer]', 'Do not call canTransform'):
                self.assertNotIn(forbidden, text,
                                 'output of process {}'.format(output.process_name))
