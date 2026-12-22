"""
Start the MPCC path-following controller of mpc_controller.

Usage:
  ros2 launch mpc_controller run_mpc.launch.py [odom_topic:=<topic>]
      [traj_topic:=<topic>] [cmd_topic:=<topic>] [config_file:=<absolute path>]
      [map_frame_id:=<frame>] [use_sim_time:=true]

The executable MPCC runs as the node mpc_controller_node, without a namespace.
The remappings rename the absolute topic names that the node really uses
(/odometry/filtered, /tracking_path and /cmd_vel). The former XML launch file
remapped names that the node never used and hard-coded its arguments, so they
had no effect (port plan H28, U4). Its intended command topic is now
cmd_topic:=/ackermann_steering_controller/cmd_vel; the default stays /cmd_vel,
the topic the node has always published.

A relative config_file is resolved against the share directory of
mpc_controller, never against the working directory (port plan H16). The
configuration directory is installed at build time, so an absolute path to
your own config.json is recommended.

A node that exits does not end the launch (no on_exit shutdown handler), as in
the former XML launch file, which did not mark the node as required (port plan
H42).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'odom_topic', default_value='/odometry/filtered',
            description='Odometry input (nav_msgs/msg/Odometry); remaps /odometry/filtered.'),
        DeclareLaunchArgument(
            'traj_topic', default_value='/tracking_path',
            description='Path to follow (sensor_msgs/msg/PointCloud2), the output of '
                        'curb_detection_ros; remaps /tracking_path.'),
        DeclareLaunchArgument(
            'cmd_topic', default_value='/cmd_vel',
            description='Velocity command output (geometry_msgs/msg/Twist, linear.x in m/s, '
                        'angular.z in rad/s); remaps /cmd_vel.'),
        DeclareLaunchArgument(
            'config_file',
            default_value=PathJoinSubstitution(
                [FindPackageShare('mpc_controller'), 'config', 'config.json']),
            description='JSON configuration of the controller (config.json, which names the '
                        'model, cost, bounds and normalization files); an absolute path, or a '
                        'path relative to the share directory of mpc_controller.'),
        DeclareLaunchArgument(
            'map_frame_id', default_value='odom',
            description='Frame of the markers predict_path, reference and project_state.'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use the simulation time of /clock (e.g. for a bag played with '
                        '--clock); the 0.05 s command timer then runs on that time.'),

        Node(
            package='mpc_controller',
            executable='MPCC',
            name='mpc_controller_node',
            output='screen',
            parameters=[{
                'config_file': ParameterValue(LaunchConfiguration('config_file'),
                                              value_type=str),
                'map_frame_id': ParameterValue(LaunchConfiguration('map_frame_id'),
                                               value_type=str),
                'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'),
                                               value_type=bool),
            }],
            remappings=[
                ('/odometry/filtered', LaunchConfiguration('odom_topic')),
                ('/tracking_path', LaunchConfiguration('traj_topic')),
                ('/cmd_vel', LaunchConfiguration('cmd_topic')),
            ]),
    ])
