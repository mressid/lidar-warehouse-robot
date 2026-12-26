from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription)
from launch.conditions import IfCondition
from launch.substitutions import (EqualsSubstitution, LaunchConfiguration,
                                  PathJoinSubstitution, PythonExpression)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('lidar_bot')
    world = PathJoinSubstitution([share, 'worlds', 'warehouse.sdf'])
    # headless:=true runs the server without the Gazebo window
    server_only = PythonExpression(
        ["'-s ' if '", LaunchConfiguration('headless'), "' == 'true' else ''"])

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('mode', default_value='seek', choices=['seek', 'wander', 'manual'],
                              description='seek: drive to objects, wander: only avoid, '
                                          'manual: you drive'),
        DeclareLaunchArgument('moving', default_value='true',
                              description='Move the workers and the cart'),
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH',
                                  PathJoinSubstitution([share, 'models'])),
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py']),
            launch_arguments={'gz_args': [server_only, '-r ', world],
                              'on_exit_shutdown': 'true'}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             parameters=[{'config_file': PathJoinSubstitution([share, 'config', 'bridge.yaml']),
                          'use_sim_time': True}]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--z', '0.24', '--frame-id', 'base_link', '--child-frame-id', 'lidar_link'],
             parameters=[{'use_sim_time': True}]),
        Node(package='lidar_bot', executable='object_seeker', output='screen',
             condition=IfCondition(EqualsSubstitution(LaunchConfiguration('mode'), 'seek'))),
        Node(package='lidar_bot', executable='obstacle_avoider', output='screen',
             condition=IfCondition(EqualsSubstitution(LaunchConfiguration('mode'), 'wander'))),
        Node(package='lidar_bot', executable='traffic', output='screen',
             condition=IfCondition(LaunchConfiguration('moving'))),
    ])
