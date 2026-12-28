from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, GroupAction,
                            IncludeLaunchDescription)
from launch.conditions import IfCondition
from launch.substitutions import (EqualsSubstitution, LaunchConfiguration,
                                  PathJoinSubstitution, PythonExpression)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def game_nodes(share):
    """mode:=game: the pieces, the links to move them, the referee and the driver."""
    movers = [f'wall_{i}' for i in range(1, 5)] + [f'person_{i}' for i in range(1, 6)]
    nodes = []
    # each piece starts outside the floor, where the referee fetches it from
    for i, name in enumerate(movers + ['point']):
        kind = name.split('_')[0]
        nodes.append(Node(
            package='ros_gz_sim', executable='create',
            arguments=['-world', 'warehouse', '-name', name, '-x', str(-9.0 + 2.0 * i),
                       '-y', '-12', '-z', '0.01',
                       '-file', PathJoinSubstitution([share, 'models', 'game', kind + '.sdf'])]))
    links = ['/world/warehouse/set_pose@ros_gz_interfaces/srv/SetEntityPose']
    for name in movers:
        links.append(f'/model/{name}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist')
        links.append(f'/model/{name}/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry')
    nodes.append(Node(package='ros_gz_bridge', executable='parameter_bridge', name='game_bridge',
                      arguments=links, parameters=[{'use_sim_time': True}]))
    nodes.append(Node(package='lidar_bot', executable='game', output='screen'))
    nodes.append(Node(package='lidar_bot', executable='explorer', output='screen',
                      arguments=['--follow']))
    return nodes


def generate_launch_description():
    share = FindPackageShare('lidar_bot')
    world = PathJoinSubstitution([share, 'worlds', 'warehouse.sdf'])
    # headless:=true runs the server without the Gazebo window
    server_only = PythonExpression(
        ["'-s ' if '", LaunchConfiguration('headless'), "' == 'true' else ''"])

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('mode', default_value='seek',
                              choices=['seek', 'explore', 'game', 'wander', 'manual'],
                              description='seek: drive to objects, explore: map everything, '
                                          'game: collect points, dodge walls and people, '
                                          'wander: only avoid, manual: you drive'),
        DeclareLaunchArgument('moving', default_value='true',
                              description='Move the workers and the cart'),
        DeclareLaunchArgument('slam', default_value=PythonExpression(
                                  ["'true' if '", LaunchConfiguration('mode'),
                                   "' in ('seek', 'explore', 'game') else 'false'"]),
                              description='Build a map with slam_toolbox and correct the position'),
        DeclareLaunchArgument('rviz', default_value=PythonExpression(
                                  ["'true' if '", LaunchConfiguration('slam'), "' == 'true' and '",
                                   LaunchConfiguration('mode'), "' != 'seek' else 'false'"]),
                              description='Open RViz with the map view'),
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
        IncludeLaunchDescription(
            PathJoinSubstitution([FindPackageShare('slam_toolbox'), 'launch',
                                  'online_async_launch.py']),
            condition=IfCondition(LaunchConfiguration('slam')),
            launch_arguments={'use_sim_time': 'true',
                              'slam_params_file':
                                  PathJoinSubstitution([share, 'config', 'slam.yaml'])}.items()),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', PathJoinSubstitution([share, 'rviz', 'slam.rviz'])],
             # without this the map flashes on Wayland: half-drawn frames are shown
             additional_env={'LIBGL_DRI3_DISABLE': '1'},
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
        Node(package='lidar_bot', executable='object_seeker', output='screen',
             condition=IfCondition(EqualsSubstitution(LaunchConfiguration('mode'), 'seek'))),
        Node(package='lidar_bot', executable='explorer', output='screen',
             condition=IfCondition(EqualsSubstitution(LaunchConfiguration('mode'), 'explore'))),
        GroupAction(game_nodes(share),
                    condition=IfCondition(EqualsSubstitution(LaunchConfiguration('mode'), 'game'))),
        Node(package='lidar_bot', executable='obstacle_avoider', output='screen',
             condition=IfCondition(EqualsSubstitution(LaunchConfiguration('mode'), 'wander'))),
        Node(package='lidar_bot', executable='traffic', output='screen',
             condition=IfCondition(LaunchConfiguration('moving'))),
    ])
