"""
Contract test of /tracking_path between curb_detection_ros and mpc_controller.

Port plan 10.2 ("contract") and T7. Both installed launch files run with
their default /tracking_path wiring: curb_detection.launch.py with the test
parameters only, run_mpc.launch.py with odom_topic:=/odom (the odometry of the
fixture), cmd_topic:=/contract/cmd_vel, the example configuration of
mpc_controller and map_frame_id:=map. A static transform map -> base_link and
the synthetic_inputs fixture with its defaults (GridMap on
/elevation_mapping/elevation_map_raw, odometry on /odom, frame map) provide
the inputs. The test proves:
  - H19 (explicit QoS): /tracking_path has exactly one publisher, the node
    curb_detection, and exactly one subscription of mpc_controller_node; both
    endpoints are RELIABLE and VOLATILE, and qos_check_compatible() reports
    OK. Both profiles come from the ROS graph, because profiles built in this
    test compare as WARNING (system-default liveliness, P22). The graph
    reports depth 0 for every endpoint (P7), so the depth 1 of both ends is
    checked by the node unit tests of both packages;
  - H24 (layout): the message keeps the layout of pcl::toROSMsg with PointXYZ
    (height 1, x/y/z FLOAT32 at offsets 0/4/8, point_step 16, little-endian,
    dense) in frame map, with finite points on the synthetic curb;
  - mpc_controller accepts the path: a reference marker carries the stamp of a
    received path, the commands are finite and linear.x never drops below the
    initial_velocity of the example model (former mpc plan P3), and its output
    has neither "Ignoring invalid tracking path", nor the frame mismatch
    warning (path and odometry are both in frame map, and mpc_controller
    applies no transform), nor the error about a non-finite command;
  - H34 (no /cmd_vel): the commands go to /contract/cmd_vel and nothing is
    published on /cmd_vel. The test node only subscribes; it creates no
    publishers;
  - H43 (placement): the test lives in curb_detection_ros because this
    package owns the C++ fixture that publishes a real GridMap; CMake
    registers it only when mpc_controller is found.
After shutdown, the processes under test (curb_detection, MPCC and the
fixture) must exit with code 0. The exit code of static_transform_publisher
is not checked: that tf2_ros tool only provides the transform, and in one
full-suite run of the code review it crashed with SIGSEGV after its SIGINT
handler had run, which says nothing about /tracking_path.
"""

import math
import os
import struct
import time
import unittest

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.actions import GroupAction
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
import launch_testing.asserts
from launch_testing.util import resolveProcesses
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy
from rclpy.qos import qos_check_compatible
from rclpy.qos import QoSCompatibility
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs.msg import PointField
from visualization_msgs.msg import Marker

TRACKING_PATH_TOPIC = '/tracking_path'
TRACKING_PATH_TYPE = 'sensor_msgs/msg/PointCloud2'
CURB_NODE = 'curb_detection'
MPC_NODE = 'mpc_controller_node'
# The /cmd_vel of MPCC is remapped to this test name (H34).
CMD_TOPIC = '/contract/cmd_vel'
# Frame of the path (map_frame_id of curb_detection), of the odometry of the
# fixture and of the mpc_controller markers.
FRAME = 'map'
# y of the curb cells of the synthetic map (kCurbY in test/node/synthetic_map.h).
CURB_Y = 1.05
# initial_velocity of config/example/model.json of mpc_controller [m/s]; the
# command never drops below it (former mpc plan P3).
INITIAL_VELOCITY = 0.3
MIN_COMMANDS = 20
# Process of MPCC in the launch output: the executable name, and the
# remapping of /cmd_vel as one of its command line tokens.
MPC_PROCESS = 'MPCC'
MPC_CMD_ARGS = ['/cmd_vel:=' + CMD_TOPIC]
# Executables whose exit code must be 0: the two nodes and the fixture.
UNDER_TEST_EXECUTABLES = ['curb_detection', 'curb_detection_synthetic_inputs', MPC_PROCESS]
# Wall-time budgets of the waits [s]. Their sum (100 s) stays below the CTest
# TIMEOUT of 120 s, so a failing run still reports its assertion messages.
GRAPH_TIMEOUT = 30.0
PATH_TIMEOUT = 20.0
REFERENCE_TIMEOUT = 20.0
COMMAND_TIMEOUT = 30.0


def include_launch_file(package, launch_file, launch_arguments):
    # Scoped, so that the launch arguments and defaults of one launch file do
    # not leak into the other: each one runs with its own default wiring.
    return GroupAction(scoped=True, actions=[
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory(package), 'launch', launch_file)),
            launch_arguments=launch_arguments.items()),
    ])


@pytest.mark.launch_test
def generate_test_description():
    # No topic arguments: /tracking_path, /odom and the GridMap input keep the
    # default names of the launch file.
    curb_detection = include_launch_file(
        'curb_detection_ros', 'curb_detection.launch.py',
        {'config': LaunchConfiguration('test_config')})
    # No traj_topic: the default /tracking_path is part of the contract.
    run_mpc = include_launch_file(
        'mpc_controller', 'run_mpc.launch.py',
        {
            'odom_topic': '/odom',
            'cmd_topic': CMD_TOPIC,
            'config_file': os.path.join(get_package_share_directory('mpc_controller'),
                                        'config', 'example', 'config.json'),
            'map_frame_id': FRAME,
        })
    static_tf = Node(
        package='tf2_ros', executable='static_transform_publisher', output='screen',
        arguments=['--frame-id', 'map', '--child-frame-id', 'base_link'])
    # Default parameters: GridMap on /elevation_mapping/elevation_map_raw,
    # odometry on /odom, both in frame map.
    fixture = ExecuteProcess(cmd=[LaunchConfiguration('fixture_exe')], output='screen')
    return LaunchDescription([
        DeclareLaunchArgument('fixture_exe', description='synthetic_inputs fixture executable'),
        DeclareLaunchArgument('test_config', description='parameter file of curb_detection'),
        static_tf,
        fixture,
        curb_detection,
        run_mpc,
        launch_testing.actions.ReadyToTest(),
    ]), {'static_tf': static_tf}


def reliable_volatile():
    return QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.VOLATILE)


def spin_until(node, condition, timeout):
    """Spin until condition() is true; return False after timeout seconds of wall time."""
    deadline = time.monotonic() + timeout
    while not condition():
        if time.monotonic() >= deadline:
            return False
        rclpy.spin_once(node, timeout_sec=0.1)
    return True


def stamp_of(msg):
    return (msg.header.stamp.sec, msg.header.stamp.nanosec)


def xyz_points(msg):
    """Return the (x, y, z) tuples of a little-endian PointCloud2 with x/y/z at 0/4/8."""
    return [struct.unpack_from('<fff', msg.data, i * msg.point_step)
            for i in range(msg.width * msg.height)]


def endpoint_names(endpoints):
    return [(endpoint.node_namespace, endpoint.node_name) for endpoint in endpoints]


class TestTrackingPathContract(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        # No arguments: the command line of the launch test holds its launch
        # arguments, which rcl would parse as (deprecated) remapping rules.
        rclpy.init(args=[])
        cls.node = rclpy.create_node('tracking_path_contract_test')
        cls.paths = []
        cls.references = []
        cls.commands = []
        cls.default_commands = []
        # Subscriptions only: the test node creates no publishers. Each test
        # waits for its own condition on these lists, so the tests do not
        # depend on their order.
        for msg_type, topic, received in (
                (PointCloud2, TRACKING_PATH_TOPIC, cls.paths),
                (Marker, '/reference', cls.references),
                (Twist, CMD_TOPIC, cls.commands),
                (Twist, '/cmd_vel', cls.default_commands)):
            cls.node.create_subscription(msg_type, topic, received.append, reliable_volatile())

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def mpc_subscriptions(self):
        # The subscription of this test node is listed too.
        return [endpoint
                for endpoint in self.node.get_subscriptions_info_by_topic(TRACKING_PATH_TOPIC)
                if endpoint.node_name == MPC_NODE]

    def test_graph_endpoints_and_qos(self):
        node = self.node
        self.assertTrue(spin_until(
            node,
            lambda: (node.get_publishers_info_by_topic(TRACKING_PATH_TOPIC)
                     and self.mpc_subscriptions()),
            GRAPH_TIMEOUT),
            'no publisher of {0} or no subscription of {1} to {0} within {2} s: publishers {3}, '
            'subscriptions {4}'.format(
                TRACKING_PATH_TOPIC, MPC_NODE, GRAPH_TIMEOUT,
                endpoint_names(node.get_publishers_info_by_topic(TRACKING_PATH_TOPIC)),
                endpoint_names(node.get_subscriptions_info_by_topic(TRACKING_PATH_TOPIC))))

        publishers = node.get_publishers_info_by_topic(TRACKING_PATH_TOPIC)
        self.assertEqual(len(publishers), 1, endpoint_names(publishers))
        publisher = publishers[0]
        self.assertEqual(
            (publisher.node_name, publisher.node_namespace, publisher.topic_type),
            (CURB_NODE, '/', TRACKING_PATH_TYPE))
        subscriptions = self.mpc_subscriptions()
        self.assertEqual(len(subscriptions), 1, endpoint_names(subscriptions))
        subscription = subscriptions[0]
        self.assertEqual((subscription.node_namespace, subscription.topic_type),
                         ('/', TRACKING_PATH_TYPE))

        # Both profiles as the ROS graph reports them; a profile built here
        # would compare as WARNING (P22). The graph reports depth 0 (P7), so
        # the depth 1 of both ends is checked by the node unit tests.
        for endpoint in (publisher, subscription):
            self.assertEqual(endpoint.qos_profile.reliability, ReliabilityPolicy.RELIABLE,
                             'reliability of {}'.format(endpoint.node_name))
            self.assertEqual(endpoint.qos_profile.durability, DurabilityPolicy.VOLATILE,
                             'durability of {}'.format(endpoint.node_name))
        compatibility, reason = qos_check_compatible(publisher.qos_profile,
                                                     subscription.qos_profile)
        self.assertEqual(compatibility, QoSCompatibility.OK, reason)

    def test_tracking_path_layout(self):
        self.assertTrue(spin_until(self.node, lambda: self.paths, PATH_TIMEOUT),
                        'no message on {} within {} s'.format(TRACKING_PATH_TOPIC, PATH_TIMEOUT))
        path = self.paths[0]
        self.assertEqual(path.header.frame_id, FRAME)
        # Layout of pcl::toROSMsg(pcl::PointCloud<pcl::PointXYZ>) (port plan H24).
        self.assertEqual(path.height, 1)
        # The spline of mpc_controller needs at least 3 points.
        self.assertGreaterEqual(path.width, 3)
        self.assertEqual(path.point_step, 16)
        self.assertEqual(path.row_step, 16 * path.width)
        self.assertEqual([(f.name, f.datatype, f.offset, f.count) for f in path.fields],
                         [('x', PointField.FLOAT32, 0, 1), ('y', PointField.FLOAT32, 4, 1),
                          ('z', PointField.FLOAT32, 8, 1)])
        self.assertFalse(path.is_bigendian)
        self.assertTrue(path.is_dense)
        self.assertEqual(len(path.data), path.row_step * path.height)
        for i, point in enumerate(xyz_points(path)):
            self.assertTrue(all(math.isfinite(value) for value in point),
                            'point {}: {}'.format(i, point))
            self.assertLessEqual(abs(point[1] - CURB_Y), 0.05, 'point {}: {}'.format(i, point))

    def test_mpc_accepts_tracking_path(self):
        # mpc_controller publishes the reference marker of an accepted path
        # with the header stamp of that path. This test node may have matched
        # the publisher of curb_detection later than mpc_controller did, so any
        # pair of received messages may match, not only the first ones.
        def accepted():
            path_stamps = {stamp_of(path) for path in self.paths}
            return any(marker.header.frame_id == FRAME and stamp_of(marker) in path_stamps
                       for marker in self.references)

        self.assertTrue(
            spin_until(self.node, accepted, REFERENCE_TIMEOUT),
            'no reference marker in frame {} with the stamp of a received path within {} s: '
            '{} paths, {} markers in frames {}'.format(
                FRAME, REFERENCE_TIMEOUT, len(self.paths), len(self.references),
                sorted({marker.header.frame_id for marker in self.references})))

    def test_commands(self):
        self.assertTrue(
            spin_until(self.node, lambda: len(self.commands) >= MIN_COMMANDS, COMMAND_TIMEOUT),
            '{} commands on {} within {} s, expected at least {}'.format(
                len(self.commands), CMD_TOPIC, COMMAND_TIMEOUT, MIN_COMMANDS))
        for i, cmd in enumerate(self.commands):
            values = (cmd.linear.x, cmd.linear.y, cmd.linear.z,
                      cmd.angular.x, cmd.angular.y, cmd.angular.z)
            self.assertTrue(all(math.isfinite(value) for value in values),
                            'command {}: {}'.format(i, cmd))
            self.assertGreaterEqual(cmd.linear.x, INITIAL_VELOCITY - 1e-6,
                                    'command {}: {}'.format(i, cmd))
        # H34: no test publishes on /cmd_vel.
        self.assertEqual(len(self.default_commands), 0,
                         '/cmd_vel is remapped to {}'.format(CMD_TOPIC))
        self.assertEqual(self.node.count_publishers('/cmd_vel'), 0)


@launch_testing.post_shutdown_test()
class TestTrackingPathContractShutdown(unittest.TestCase):

    def test_exit_codes(self, proc_info, static_tf):
        # Exit code 0 for the processes under test only. static_transform_publisher
        # (tf2_ros) only provides map -> base_link, and in one full-suite run of
        # the code review it crashed with SIGSEGV after its SIGINT handler had
        # run; its exit code says nothing about /tracking_path. The action
        # object identifies it, so no process name has to be matched.
        under_test = [process for process in proc_info.processes() if process is not static_tf]
        # launch names a process '<executable>-<n>'. The expected list keeps
        # the check from passing when a process is missing.
        self.assertCountEqual(
            [process.process_details['name'].rsplit('-', 1)[0] for process in under_test],
            UNDER_TEST_EXECUTABLES)
        for process in under_test:
            launch_testing.asserts.assertExitCodes(proc_info, process=process)

    def test_mpc_output(self, proc_output):
        process = resolveProcesses(proc_output, process=MPC_PROCESS, cmd_args=MPC_CMD_ARGS)[0]
        # stdout and stderr of the process, joined: a message may be split
        # across output chunks.
        text = ''.join(output.text.decode(errors='replace') for output in proc_output[process])
        # The startup summary proves that this is the MPCC of this test, and
        # keeps the negative checks below from passing on an empty output.
        self.assertIn('publishes ' + CMD_TOPIC, text)
        self.assertIn('subscribes /odom', text)
        self.assertNotIn('Ignoring invalid tracking path', text)
        self.assertNotIn('differs from odometry frame', text)
        self.assertNotIn('non-finite command', text)
