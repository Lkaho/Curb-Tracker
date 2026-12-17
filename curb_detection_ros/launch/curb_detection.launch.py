"""
Start the curb_detection node of curb_detection_ros, optionally with rviz2.

Usage:
  ros2 launch curb_detection_ros curb_detection.launch.py [config:=<file>]
      [odom_topic:=<topic>] [elevation_map_topic:=<topic>]
      [tracking_path_topic:=<topic>] [use_sim_time:=true] [rviz:=true]

The node is named curb_detection. The former ROS1 launch file had to use this
name, because the node read its parameters from the /curb_detection/
namespace; the ROS2 parameter file applies its "/**" section to any node name,
so the name is now only the name in the ROS graph (port plan H28).

rviz2 is not a dependency of this package; it is needed only for rviz:=true
(port plan H30).

A node that exits does not end the launch (no on_exit shutdown handler), as
in the former ROS1 launch file, which did not mark the node as required (port
plan H42).
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)

    return LaunchDescription([
        DeclareLaunchArgument(
            'config',
            default_value=PathJoinSubstitution(
                [FindPackageShare('curb_detection_ros'), 'config', 'curb_detection.yaml']),
            description='ROS2 parameter file of the node ("/**" and ros__parameters); '
                        'the default is the example file installed with this package.'),
        DeclareLaunchArgument(
            'odom_topic', default_value='/odom',
            description='Odometry input (nav_msgs/msg/Odometry); remaps /odom.'),
        DeclareLaunchArgument(
            'elevation_map_topic', default_value='/elevation_mapping/elevation_map_raw',
            description='Elevation map input (grid_map_msgs/msg/GridMap); '
                        'remaps /elevation_mapping/elevation_map_raw.'),
        DeclareLaunchArgument(
            'tracking_path_topic', default_value='/tracking_path',
            description='Tracked curb path output (sensor_msgs/msg/PointCloud2), '
                        'the input of mpc_controller; remaps /tracking_path.'),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use the simulation time of /clock (e.g. for a bag played with '
                        '--clock) for the node and rviz2.'),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='Also start rviz2 with the configuration of this package '
                        '(rviz2 must be installed).'),

        # The parameter file comes first; use_sim_time from the launch argument
        # overrides a value in the file. The remappings rename the absolute topic
        # names of the node.
        Node(
            package='curb_detection_ros',
            executable='curb_detection',
            name='curb_detection',
            output='screen',
            parameters=[LaunchConfiguration('config'), {'use_sim_time': use_sim_time}],
            remappings=[
                ('/odom', LaunchConfiguration('odom_topic')),
                ('/elevation_mapping/elevation_map_raw',
                 LaunchConfiguration('elevation_map_topic')),
                ('/tracking_path', LaunchConfiguration('tracking_path_topic')),
            ]),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', PathJoinSubstitution(
                [FindPackageShare('curb_detection_ros'), 'rviz', 'curb_detection.rviz'])],
            parameters=[{'use_sim_time': use_sim_time}],
            condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
