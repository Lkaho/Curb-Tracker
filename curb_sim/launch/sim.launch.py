"""
Start a curb world in Gazebo Classic with the simulated Hunter 2.

Usage:
  ros2 launch curb_sim sim.launch.py [scenario:=<name>] [gui:=true]
      [camera:=true [camera_rate:=<Hz>]] [world:=<file>] [x:=<m>] [y:=<m>] [z:=<m>]
      [yaw:=<rad>]

Starts gzserver (and gzclient with gui:=true), robot_state_publisher, spawns
the vehicle, and starts sim_vehicle (/cmd_vel -> vehicle, /odom and TF
odom -> base_footprint), elevation_map (/rs_points ->
/elevation_mapping/elevation_map_raw) and the static TF base_link ->
map_center (2 m ahead, the base frame of the curb detector's crop window).
Every node uses the simulation time.

scenario:=<name> selects one of the generated scenarios (scenarios/<name>.yaml
of this package, or the path of such a file): its world
worlds/<name>.world and its start pose, on the road 0.65 m to the right of the
curb line; world, x, y, z and yaw are then ignored.

Without a scenario the world is worlds/simple_cross_curb.world (argument
world) and the pose is that of the arguments. Their defaults put the vehicle
on the west road of that world near the crossing, heading west (-x), 0.8 m to
the right of the centre line of the south curb (y = -4.15), which runs 52 m to
x = -56 on its left. base_footprint is spawned on the top of the road
(z = 0.02), so the wheels stand on the road; the odometry frame starts there
(z = 0 in odom). mpc_controller follows a line 0.8 m to the right of the
detected curb.

camera:=true adds the chase camera of urdf/hunter2.urdf.xacro
(/chase_camera/image_raw, 1280 x 720, camera_rate images per second of
simulation time, 20 by default) and starts gzserver with its lockstep option,
so that the simulation waits for the rendering and no frame is skipped.
Rendering needs a display (an X server or Xvfb; software rendering works, at
a few images per second).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _world_and_pose(context):
    """World file and spawn pose (x, y, z, yaw as strings) of the arguments."""
    scenario_name = LaunchConfiguration('scenario').perform(context)
    if not scenario_name:
        return (LaunchConfiguration('world').perform(context),
                [LaunchConfiguration(name).perform(context) for name in ('x', 'y', 'z', 'yaw')])
    from curb_sim_tools.scenario import find_scenario

    share = get_package_share_directory('curb_sim')
    scenario = find_scenario(scenario_name, os.path.join(share, 'scenarios'))
    x, y, yaw = scenario.spawn_pose()
    return (os.path.join(share, 'worlds', f'{scenario.name}.world'),
            [repr(float(v)) for v in (x, y, scenario.profile['road_top'], yaw)])


def _simulation(context):
    share = FindPackageShare('curb_sim')
    gazebo_launch = PathJoinSubstitution([FindPackageShare('gazebo_ros'), 'launch'])
    world, (x, y, z, yaw) = _world_and_pose(context)

    robot_description = ParameterValue(
        Command(['xacro ', PathJoinSubstitution([share, 'urdf', 'hunter2.urdf.xacro']),
                 ' lidar_horizontal_samples:=', LaunchConfiguration('lidar_horizontal_samples'),
                 ' camera:=', LaunchConfiguration('camera'),
                 ' camera_rate:=', LaunchConfiguration('camera_rate')]),
        value_type=str)

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([gazebo_launch, 'gzserver.launch.py'])),
            launch_arguments={
                'world': world,
                'params_file': PathJoinSubstitution([share, 'config', 'gazebo_params.yaml']),
                'lockstep': LaunchConfiguration('camera'),
            }.items()),

        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description, 'use_sim_time': True}]),

        # base_footprint stands on the road surface (z).
        Node(
            package='gazebo_ros',
            executable='spawn_entity.py',
            output='screen',
            arguments=['-entity', 'hunter2', '-topic', 'robot_description',
                       '-x', x, '-y', y, '-z', z, '-Y', yaw]),
    ]


def generate_launch_description():
    share = FindPackageShare('curb_sim')
    gazebo_launch = PathJoinSubstitution([FindPackageShare('gazebo_ros'), 'launch'])
    sim_time = {'use_sim_time': True}

    return LaunchDescription([
        DeclareLaunchArgument(
            'scenario', default_value='',
            description='Generated scenario (name or YAML file); replaces world, x, y, z, yaw.'),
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
            description='Spawn height of base_footprint [m] (top of the road).'),
        DeclareLaunchArgument('yaw', default_value='3.14159265', description='Spawn yaw [rad].'),
        DeclareLaunchArgument(
            'lidar_horizontal_samples', default_value='900',
            description='Horizontal samples of the LiDAR per revolution (CPU cost).'),
        DeclareLaunchArgument(
            'camera', default_value='false',
            description='Add the chase camera (/chase_camera/image_raw) and run gzserver '
                        'in lockstep with it.'),
        DeclareLaunchArgument(
            'camera_rate', default_value='20',
            description='Images of the chase camera per second of simulation time.'),

        OpaqueFunction(function=_simulation),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([gazebo_launch, 'gzclient.launch.py'])),
            condition=IfCondition(LaunchConfiguration('gui'))),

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
