"""
Exit codes of MPCC for invalid configurations (port plan 10.3, H17, H26).

Four instances run side by side, each with its topics remapped to /exitc/...:
  (a) the installed launch file with config_file:=/nonexistent/config.json:
      FATAL naming the file and exit code 1 within 10 s;
  (b) the executable with -p config_file:=42: FATAL "... must be a string" and
      exit code 1 within 10 s;
  (c) the installed launch file without config_file: the output names the
      default <share>/config/config.json (P21). Without that file (as in a
      clean build) it is the FATAL message; with a config.json of the user it
      is the startup INFO summary and the node keeps running, so this case
      has no exit-code assertion;
  (d) the executable with a parameter file in the form of the former ROS1
      parameters (no ros__parameters): rclcpp::init rejects it, and the node
      must exit with code 1 instead of aborting.
"""

import atexit
import os
import tempfile
import time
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
from launch_testing.util import NoMatchingProcessException
from launch_testing.util import resolveProcesses
import pytest

# Process name of the node started by the launch file (the executable name).
MPC_PROCESS = 'MPCC'
# The two launch file instances differ in their /cmd_vel remapping.
MISSING_CONFIG_ARGS = ['/cmd_vel:=/exitc/missing/cmd_vel']
DEFAULT_CONFIG_ARGS = ['/cmd_vel:=/exitc/cmd_vel']
# Names of the processes of cases (b) and (d); they must not contain MPC_PROCESS.
TYPE_CLI_PROCESS = 'mpc_config_type_cli'
ROS1_PARAMS_CLI_PROCESS = 'mpc_ros1_params_cli'
EXIT_TIMEOUT = 10.0


def write_ros1_params():
    """Write a parameter file in the form of the former ROS1 parameters."""
    fd, path = tempfile.mkstemp(prefix='mpc_controller_ros1_', suffix='.yaml')
    with os.fdopen(fd, 'w') as f:
        f.write('mpc_controller:\n  config_file: /nonexistent/config.json\n'
                '  map_frame_id: odom\n')
    atexit.register(remove_file, path)
    return path


def remove_file(path):
    if os.path.exists(path):
        os.remove(path)


def include_run_mpc(**launch_arguments):
    # Scoped, so that the launch arguments of one case cannot leak into another
    # (the config_file of case (a) into case (c) in particular).
    return GroupAction(scoped=True, actions=[
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('mpc_controller'), 'launch', 'run_mpc.launch.py')),
            launch_arguments=launch_arguments.items()),
    ])


def remappings(case):
    """Remap the three topics of the executable to /exitc/<case>/..."""
    return ['-r', '/cmd_vel:=/exitc/{}/cmd_vel'.format(case),
            '-r', '/odometry/filtered:=/exitc/{}/odom'.format(case),
            '-r', '/tracking_path:=/exitc/{}/tracking_path'.format(case)]


@pytest.mark.launch_test
@launch_testing.markers.keep_alive
def generate_test_description():
    ros1_params = write_ros1_params()
    return LaunchDescription([
        DeclareLaunchArgument('mpc_exe', description='MPCC executable'),
        include_run_mpc(config_file='/nonexistent/config.json',
                        cmd_topic='/exitc/missing/cmd_vel',
                        odom_topic='/exitc/missing/odom',
                        traj_topic='/exitc/missing/tracking_path'),
        ExecuteProcess(
            cmd=[LaunchConfiguration('mpc_exe'), '--ros-args', '-p', 'config_file:=42',
                 *remappings('type')],
            name=TYPE_CLI_PROCESS, output='screen'),
        include_run_mpc(odom_topic='/exitc/odom',
                        traj_topic='/exitc/tracking_path',
                        cmd_topic='/exitc/cmd_vel'),
        ExecuteProcess(
            cmd=[LaunchConfiguration('mpc_exe'), '--ros-args', '--params-file', ros1_params,
                 *remappings('ros1_params')],
            name=ROS1_PARAMS_CLI_PROCESS, output='screen'),
        launch_testing.actions.ReadyToTest(),
    ]), {'ros1_params': ros1_params}


def assert_exits_with_code_1(proc_info, process, cmd_args):
    proc_info.assertWaitForShutdown(process=process, cmd_args=cmd_args, timeout=EXIT_TIMEOUT)
    launch_testing.asserts.assertExitCodes(proc_info, [1], process=process, cmd_args=cmd_args)


def assert_in_stderr(proc_output, text, process, cmd_args):
    # The output is read asynchronously, so it may arrive after the exit event.
    proc_output.assertWaitFor(text, process=process, cmd_args=cmd_args, timeout=5,
                              stream='stderr')


def output_text(proc_output, process, cmd_args):
    """Return stdout and stderr of the process so far ('' before its first output)."""
    try:
        resolved = resolveProcesses(proc_output, process=process, cmd_args=cmd_args)[0]
    except NoMatchingProcessException:
        return ''
    return ''.join(output.text.decode(errors='replace') for output in proc_output[resolved])


def wait_for_output(proc_output, text, process, cmd_args, timeout):
    """
    Wait until text appears on stdout or stderr of the process.

    proc_output.assertWaitFor reads a single stream (stderr unless stream= says
    otherwise), so both streams are read here.
    """
    deadline = time.monotonic() + timeout
    while text not in output_text(proc_output, process, cmd_args):
        if time.monotonic() >= deadline:
            return False
        time.sleep(0.1)
    return True


class TestMpcExitCodes(unittest.TestCase):

    def test_a_missing_config_file(self, proc_info, proc_output):
        assert_exits_with_code_1(proc_info, MPC_PROCESS, MISSING_CONFIG_ARGS)
        assert_in_stderr(proc_output, '/nonexistent/config.json', MPC_PROCESS,
                         MISSING_CONFIG_ARGS)

    def test_b_config_file_not_a_string(self, proc_info, proc_output):
        assert_exits_with_code_1(proc_info, TYPE_CLI_PROCESS, None)
        assert_in_stderr(proc_output, 'config_file must be a string', TYPE_CLI_PROCESS, None)

    def test_c_default_config_file(self, proc_output):
        default_config = os.path.join(
            get_package_share_directory('mpc_controller'), 'config', 'config.json')
        self.assertTrue(
            wait_for_output(proc_output, default_config, MPC_PROCESS, DEFAULT_CONFIG_ARGS,
                            EXIT_TIMEOUT),
            'the output does not name {}: {}'.format(
                default_config, output_text(proc_output, MPC_PROCESS, DEFAULT_CONFIG_ARGS)))

    def test_d_ros1_parameter_file(self, proc_info, proc_output, ros1_params):
        cmd_args = [ros1_params]
        assert_exits_with_code_1(proc_info, ROS1_PARAMS_CLI_PROCESS, cmd_args)
        assert_in_stderr(proc_output, 'ros__parameters', ROS1_PARAMS_CLI_PROCESS, cmd_args)


@launch_testing.post_shutdown_test()
class TestMpcExitCodesShutdown(unittest.TestCase):

    def test_invalid_configurations_exit_with_code_1(self, proc_info, ros1_params):
        # Case (c) is left out: its exit code depends on the installed files.
        for process, cmd_args in ((MPC_PROCESS, MISSING_CONFIG_ARGS),
                                  (TYPE_CLI_PROCESS, None),
                                  (ROS1_PARAMS_CLI_PROCESS, [ros1_params])):
            launch_testing.asserts.assertExitCodes(
                proc_info, [1], process=process, cmd_args=cmd_args)

    def test_no_abort(self, proc_output):
        # Case (d) in particular: no uncaught exception (std::terminate).
        for output in proc_output:
            self.assertNotIn('terminate called', output.text.decode(errors='replace'),
                             'output of process {}'.format(output.process_name))
