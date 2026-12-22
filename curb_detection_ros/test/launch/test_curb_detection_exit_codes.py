"""
Exit codes of the curb_detection node for invalid parameters (port plan 10.2, H26).

Three cases run side by side, each must end with FATAL and exit code 1 within
10 s:
  (a) the installed launch file with test/config/invalid_params.yaml: one FATAL
      message lists every invalid parameter; the integer given for the double
      crop_x_up is accepted;
  (b) the executable with -p min_p_in_radius:=2.5;
  (c) the installed launch file with a parameter file in the flat format of
      the former ROS1 node (no "/**" and no ros__parameters): rclcpp::init
      rejects it, and the node must exit with code 1 instead of aborting.
"""

import atexit
import os
import tempfile
import unittest

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.actions import GroupAction
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import launch_testing.markers
from launch_testing.util import resolveProcesses
import pytest

# Process name of the node started by the launch file (the executable name).
CURB_PROCESS = 'curb_detection'
# Name of the process of case (b).
CLI_PROCESS = 'min_p_in_radius_cli'
EXIT_TIMEOUT = 10.0


def write_flat_config():
    """Write a parameter file in the flat format of the former ROS1 node."""
    fd, path = tempfile.mkstemp(prefix='curb_detection_flat_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        f.write('curb_detection_rate: 2.0\nmin_p_in_radius: 3\n')
    atexit.register(remove_file, path)
    return path


def remove_file(path):
    if os.path.exists(path):
        os.remove(path)


def include_curb_detection(config):
    # Scoped, so that the launch arguments of one case cannot leak into another.
    return GroupAction(scoped=True, actions=[
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('curb_detection_ros'), 'launch',
                'curb_detection.launch.py')),
            launch_arguments={'config': config}.items()),
    ])


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    flat_config = write_flat_config()
    return LaunchDescription([
        DeclareLaunchArgument('curb_exe', description='curb_detection executable'),
        DeclareLaunchArgument('invalid_config', description='invalid parameter file'),
        include_curb_detection(LaunchConfiguration('invalid_config')),
        ExecuteProcess(
            cmd=[LaunchConfiguration('curb_exe'), '--ros-args', '-p', 'min_p_in_radius:=2.5'],
            name=CLI_PROCESS, output='screen'),
        include_curb_detection(flat_config),
        launch_testing.actions.ReadyToTest(),
    ]), {'flat_config': flat_config}


def assert_exits_with_code_1(proc_info, process, cmd_args):
    proc_info.assertWaitForShutdown(process=process, cmd_args=cmd_args, timeout=EXIT_TIMEOUT)
    launch_testing.asserts.assertExitCodes(proc_info, [1], process=process, cmd_args=cmd_args)


def assert_in_stderr(proc_output, text, process, cmd_args):
    # The output is read asynchronously, so it may arrive after the exit event.
    proc_output.assertWaitFor(text, process=process, cmd_args=cmd_args, timeout=5,
                              stream='stderr')


class TestCurbDetectionExitCodes(unittest.TestCase):

    def test_a_invalid_parameter_file(self, proc_info, proc_output, test_args):
        cmd_args = [test_args['invalid_config']]
        assert_exits_with_code_1(proc_info, CURB_PROCESS, cmd_args)
        for text in ('Invalid curb_detection parameters:', 'curb_detection_rate', 'min_p_in_radius',
                     'ENABLE_DBSCAN'):
            assert_in_stderr(proc_output, text, CURB_PROCESS, cmd_args)

    def test_b_non_integral_integer(self, proc_info, proc_output):
        assert_exits_with_code_1(proc_info, CLI_PROCESS, None)
        assert_in_stderr(proc_output, 'min_p_in_radius must be an integer, got 2.5', CLI_PROCESS, None)

    def test_c_flat_parameter_file(self, proc_info, proc_output, flat_config):
        cmd_args = [flat_config]
        assert_exits_with_code_1(proc_info, CURB_PROCESS, cmd_args)
        assert_in_stderr(proc_output, 'ros__parameters', CURB_PROCESS, cmd_args)


@launch_testing.post_shutdown_test()
class TestCurbDetectionExitCodesShutdown(unittest.TestCase):

    def test_all_exit_with_code_1(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, [1])

    def test_integer_for_double_is_accepted(self, proc_output, test_args):
        # Case (a): the error list has no line for crop_x_up.
        process = resolveProcesses(
            proc_output, process=CURB_PROCESS, cmd_args=[test_args['invalid_config']])[0]
        stderr = ''.join(output.text.decode(errors='replace')
                         for output in proc_output[process] if output.from_stderr)
        error_lines = [line for line in stderr.splitlines() if line.startswith('  - ')]
        self.assertTrue(error_lines, stderr)  # the check below is not vacuous
        for line in error_lines:
            self.assertFalse(line.startswith('  - crop_x_up'), line)

    def test_no_abort(self, proc_output):
        # Case (c) in particular: no uncaught exception (std::terminate).
        for output in proc_output:
            self.assertNotIn('terminate called', output.text.decode(errors='replace'),
                             'output of process {}'.format(output.process_name))
