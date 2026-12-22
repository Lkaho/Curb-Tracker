"""
Closed-loop curb following in simulation: the curb world (sim.launch.py),
curb_detection_ros and mpc_controller.

Usage:
  ros2 launch curb_sim curb_following.launch.py [scenario:=<name>] [gui:=true]
      [rviz:=true] [record:=true [bag:=<directory>]]
      [camera:=true [frames:=<directory>] [camera_rate:=<Hz>]]
      [stop_after:=scenario|<seconds>] [chamfer_distance_threshold:=<m>]

scenario:=<name> runs one of the generated scenarios (see sim.launch.py and
scenarios/); without it the world is worlds/simple_cross_curb.world (argument
world) with the start pose of the arguments x, y, z and yaw.

record:=true also records the topics that scripts/render_video.py draws
(RECORD_TOPICS) with "ros2 bag record --use-sim-time", into bag:=<directory>
(default: the rosbag2_<date> directory of ros2 bag, in the working
directory). Render the video afterwards with
  ros2 run curb_sim render_video.py <directory> <video>.mp4

camera:=true adds the chase camera of the vehicle and saves its images as
JPEG files named by their simulation time [ns] into frames:=<directory>
(default: frames), for scripts/render_demo.py. See sim.launch.py for what the
camera needs.

stop_after:=<seconds> ends the launch when the simulation time reaches that
many seconds, and stop_after:=scenario when the duration of the scenario is
over (the vehicle is then past its goal), so that a recorded run ends by
itself. Without it the launch runs until Ctrl-C.

chamfer_distance_threshold:=<m> runs curb_detection with this value of its
parameter of the same name instead of the one of the parameter file
(curb_config); 0.0 switches the comparison with the tracked curb off, so that
the detector keeps the largest cluster of every frame. For runs that compare
the two.

Data flow:
  Gazebo LiDAR /rs_points -> elevation_map -> /elevation_mapping/elevation_map_raw
  -> curb_detection -> /tracking_path -> mpc_controller -> /cmd_vel
  -> sim_vehicle -> /sim/cmd_vel -> Gazebo (planar_move)
  Gazebo /sim/ground_truth -> sim_vehicle -> /odom (+ TF odom -> base_footprint)
  -> curb_detection and mpc_controller

mpc_controller follows a line 0.8 m to the right of the detected curb, so the
curb must be on the left of the vehicle (the default spawn pose of
sim.launch.py).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, ExecuteProcess,
                            IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


# Topics of the record option: the inputs of scripts/render_video.py,
# scripts/evaluate_run.py and scripts/render_demo.py (the point cloud
# /rs_points is left out: about 0.5 MB per message).
RECORD_TOPICS = [
    '/sim/ground_truth', '/odom', '/cmd_vel', '/tracking_path',
    '/elevation_mapping/elevation_map_raw',
    '/curb_before_filter', '/curb_after_DBSCAN', '/curb', '/fitted_fusion_curb',
    '/associate_curb_candidate_points', '/crop_elevation_map',
    '/predict_path', '/reference', '/project_state',
]


def _record(context):
    command = ['ros2', 'bag', 'record', '--use-sim-time']
    bag = LaunchConfiguration('bag').perform(context)
    if bag:
        command += ['-o', bag]
    return [ExecuteProcess(cmd=command + RECORD_TOPICS, output='screen',
                           condition=IfCondition(LaunchConfiguration('record')))]


def _detection(context):
    """curb_detection, with the chamfer_distance_threshold of the arguments if one is given."""
    config = LaunchConfiguration('curb_config').perform(context)
    threshold = LaunchConfiguration('chamfer_distance_threshold').perform(context)
    actions = []
    if threshold:
        import tempfile

        import yaml

        # A copy of the parameter file with the other value: the node takes its
        # parameters from one file.
        with open(config, encoding='utf-8') as stream:
            parameters = yaml.safe_load(stream)
        sections = [section['ros__parameters'] for section in parameters.values()
                    if isinstance(section, dict) and 'ros__parameters' in section]
        if not sections:
            raise RuntimeError(f'{config} has no ros__parameters section')
        for section in sections:
            section['chamfer_distance_threshold'] = float(threshold)
        handle, config = tempfile.mkstemp(prefix='curb_detection_', suffix='.yaml')
        with os.fdopen(handle, 'w', encoding='utf-8') as out:
            yaml.safe_dump(parameters, out)

        def remove_copy(event, context, path=config):
            if os.path.isfile(path):
                os.remove(path)

        actions.append(RegisterEventHandler(OnShutdown(on_shutdown=remove_copy)))
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('curb_detection_ros'), 'launch', 'curb_detection.launch.py'])),
        launch_arguments={
            'config': config,
            'odom_topic': '/odom',
            'use_sim_time': 'true',
            'rviz': LaunchConfiguration('rviz'),
        }.items()))
    return actions


def _stop_after(context):
    """The node that ends the launch at a simulation time, if one is asked for."""
    limit = LaunchConfiguration('stop_after').perform(context)
    if not limit:
        return []
    if limit == 'scenario':
        name = LaunchConfiguration('scenario').perform(context)
        if not name:
            raise RuntimeError('stop_after:=scenario needs scenario:=<name>')
        from curb_sim_tools.scenario import find_scenario

        scenarios = os.path.join(get_package_share_directory('curb_sim'), 'scenarios')
        limit = repr(float(find_scenario(name, scenarios).duration))
    else:
        float(limit)  # anything else must be a number of seconds
    stop = Node(package='curb_sim', executable='stop_after.py', output='screen',
                arguments=[limit])
    return [stop, RegisterEventHandler(OnProcessExit(
        target_action=stop,
        on_exit=[EmitEvent(event=Shutdown(reason='the time of stop_after is over'))]))]


def generate_launch_description():
    share = FindPackageShare('curb_sim')

    def include(package, launch_file, arguments):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare(package), 'launch', launch_file])),
            launch_arguments=arguments.items())

    return LaunchDescription([
        DeclareLaunchArgument(
            'scenario', default_value='',
            description='Generated scenario (name or YAML file); replaces world, x, y, z, yaw.'),
        DeclareLaunchArgument(
            'world',
            default_value=PathJoinSubstitution([share, 'worlds', 'simple_cross_curb.world']),
            description='Gazebo world file.'),
        DeclareLaunchArgument('gui', default_value='false', description='Also start gzclient.'),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='Also start rviz2 with the configuration of curb_detection_ros.'),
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
            description='Add the chase camera and save its images (see frames).'),
        DeclareLaunchArgument(
            'frames', default_value='frames',
            description='Directory of the images of the chase camera (camera:=true).'),
        DeclareLaunchArgument(
            'camera_rate', default_value='20',
            description='Images of the chase camera per second of simulation time.'),
        DeclareLaunchArgument(
            'record', default_value='false',
            description='Also record RECORD_TOPICS with ros2 bag (for the scripts).'),
        DeclareLaunchArgument(
            'bag', default_value='',
            description='Output directory of the recording (must not exist); empty: the '
                        'default rosbag2_<date> name of ros2 bag.'),
        DeclareLaunchArgument(
            'stop_after', default_value='',
            description='End the launch at this simulation time [s], or with "scenario" '
                        'when the duration of the scenario is over; empty: run until '
                        'Ctrl-C.'),
        DeclareLaunchArgument(
            'curb_config',
            default_value=PathJoinSubstitution([share, 'config', 'curb_detection_sim.yaml']),
            description='Parameter file of curb_detection.'),
        DeclareLaunchArgument(
            'chamfer_distance_threshold', default_value='',
            description='Run curb_detection with this chamfer_distance_threshold [m] instead '
                        'of the one of curb_config; 0.0: keep the largest cluster of every '
                        'frame. Empty: as in curb_config.'),
        DeclareLaunchArgument(
            'mpc_config',
            default_value=PathJoinSubstitution([share, 'config', 'mpc', 'config.json']),
            description='config.json of mpc_controller (car_l = 0.65 m, the simulated vehicle).'),

        include('curb_sim', 'sim.launch.py', {
            'scenario': LaunchConfiguration('scenario'),
            'world': LaunchConfiguration('world'),
            'camera': LaunchConfiguration('camera'),
            'camera_rate': LaunchConfiguration('camera_rate'),
            'gui': LaunchConfiguration('gui'),
            'x': LaunchConfiguration('x'),
            'y': LaunchConfiguration('y'),
            'z': LaunchConfiguration('z'),
            'yaw': LaunchConfiguration('yaw'),
            'lidar_horizontal_samples': LaunchConfiguration('lidar_horizontal_samples'),
        }),
        OpaqueFunction(function=_detection),
        include('mpc_controller', 'run_mpc.launch.py', {
            'odom_topic': '/odom',
            'cmd_topic': '/cmd_vel',
            'config_file': LaunchConfiguration('mpc_config'),
            'map_frame_id': 'odom',
            'use_sim_time': 'true',
        }),
        OpaqueFunction(function=_record),
        OpaqueFunction(function=_stop_after),
        Node(
            package='curb_sim',
            executable='record_frames.py',
            output='screen',
            arguments=[LaunchConfiguration('frames')],
            parameters=[{'use_sim_time': True}],
            condition=IfCondition(LaunchConfiguration('camera'))),
    ])
