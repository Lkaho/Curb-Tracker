"""
Closed-loop curb following in simulation: the curb world (sim.launch.py),
curb_detection_ros and mpc_controller.

Usage:
  ros2 launch curb_sim curb_following.launch.py [gui:=true] [rviz:=true]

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

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('curb_sim')

    def include(package, launch_file, arguments):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare(package), 'launch', launch_file])),
            launch_arguments=arguments.items())

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false', description='Also start gzclient.'),
        DeclareLaunchArgument(
            'rviz', default_value='false',
            description='Also start rviz2 with the configuration of curb_detection_ros.'),
        DeclareLaunchArgument('x', default_value='-6.0', description='Spawn x [m].'),
        DeclareLaunchArgument('y', default_value='-3.35', description='Spawn y [m].'),
        DeclareLaunchArgument('yaw', default_value='3.14159265', description='Spawn yaw [rad].'),
        DeclareLaunchArgument(
            'lidar_horizontal_samples', default_value='900',
            description='Horizontal samples of the LiDAR per revolution (CPU cost).'),
        DeclareLaunchArgument(
            'curb_config',
            default_value=PathJoinSubstitution([share, 'config', 'curb_detection_sim.yaml']),
            description='Parameter file of curb_detection.'),
        DeclareLaunchArgument(
            'mpc_config',
            default_value=PathJoinSubstitution([share, 'config', 'mpc', 'config.json']),
            description='config.json of mpc_controller (car_l = 0.55 m, the simulated vehicle).'),

        include('curb_sim', 'sim.launch.py', {
            'gui': LaunchConfiguration('gui'),
            'x': LaunchConfiguration('x'),
            'y': LaunchConfiguration('y'),
            'yaw': LaunchConfiguration('yaw'),
            'lidar_horizontal_samples': LaunchConfiguration('lidar_horizontal_samples'),
        }),
        include('curb_detection_ros', 'curb_detection.launch.py', {
            'config': LaunchConfiguration('curb_config'),
            'odom_topic': '/odom',
            'use_sim_time': 'true',
            'rviz': LaunchConfiguration('rviz'),
        }),
        include('mpc_controller', 'run_mpc.launch.py', {
            'odom_topic': '/odom',
            'cmd_topic': '/cmd_vel',
            'config_file': LaunchConfiguration('mpc_config'),
            'map_frame_id': 'odom',
            'use_sim_time': 'true',
        }),
    ])
