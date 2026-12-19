"""
Start the curb world in Gazebo Classic with the simulated Hunter 2.

Usage:
  ros2 launch curb_sim sim.launch.py [gui:=true] [world:=<file>]
      [x:=<m>] [y:=<m>] [z:=<m>] [yaw:=<rad>]

Starts gzserver (and gzclient with gui:=true), robot_state_publisher, spawns
the vehicle, and starts sim_vehicle (/cmd_vel -> vehicle, /odom and TF
odom -> base_footprint), elevation_map (/rs_points ->
/elevation_mapping/elevation_map_raw) and the static TF base_link ->
map_center (2 m ahead, the base frame of the curb detector's crop window).
Every node uses the simulation time.

The default pose puts the vehicle on the west road of the world near the
crossing, heading west (-x), 0.8 m to the right of the centre line of the
south curb (y = -4.15), which runs 52 m to x = -56 on its left.
base_footprint is spawned on the top of the road boxes (z = 0.02), so the
wheels stand on the road; the odometry frame starts there (z = 0 in odom).
mpc_controller follows a line 0.8 m to the right of the detected curb.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('curb_sim')
    gazebo_launch = PathJoinSubstitution([FindPackageShare('gazebo_ros'), 'launch'])
    sim_time = {'use_sim_time': True}

    robot_description = ParameterValue(
        Command(['xacro ', PathJoinSubstitution([share, 'urdf', 'hunter2.urdf.xacro']),
                 ' lidar_horizontal_samples:=', LaunchConfiguration('lidar_horizontal_samples')]),
        value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument(
            'world',
            default_value=PathJoinSubstitution([share, 'worlds', 'simple_cross_curb.world']),
            description='Gazebo world file.'),
        DeclareLaunchArgument('gui', default_value='false',
                              description='Also start gzclient.'),
        DeclareLaunchArgument('x', default_value='-6.0', description='Spawn x [m].'),
        DeclareLaunchArgument('y', default_value='-3.35', description='Spawn y [m].'),
        DeclareLaunchArgument(
            'z', default_value='0.02',
            description='Spawn height of base_footprint [m] (top of the road boxes).'),
        DeclareLaunchArgument('yaw', default_value='3.14159265', description='Spawn yaw [rad].'),
        DeclareLaunchArgument(
            'lidar_horizontal_samples', default_value='900',
            description='Horizontal samples of the LiDAR per revolution (CPU cost).'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([gazebo_launch, 'gzserver.launch.py'])),
            launch_arguments={
                'world': LaunchConfiguration('world'),
                'params_file': PathJoinSubstitution([share, 'config', 'gazebo_params.yaml']),
            }.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([gazebo_launch, 'gzclient.launch.py'])),
            condition=IfCondition(LaunchConfiguration('gui'))),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description, 'use_sim_time': True}]),

        # base_footprint stands on the road surface (argument z).
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            output='screen',
            arguments=['-entity', 'hunter2', '-topic', 'robot_description',
                       '-x', LaunchConfiguration('x'), '-y', LaunchConfiguration('y'),
                       '-z', LaunchConfiguration('z'), '-Y', LaunchConfiguration('yaw')]),

        Node(
            package='curb_sim',
            executable='sim_vehicle',
            output='screen',
            parameters=[PathJoinSubstitution([share, 'config', 'vehicle.yaml']), sim_time]),

        Node(
            package='curb_sim',
            executable='elevation_map',
            output='screen',
            parameters=[PathJoinSubstitution([share, 'config', 'elevation_map.yaml']), sim_time]),

        Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_center_publisher',
            arguments=['--x', '2.0', '--frame-id', 'base_link', '--child-frame-id', 'map_center'],
            parameters=[sim_time]),
    ])
