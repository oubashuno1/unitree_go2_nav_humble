from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_nav2_rviz = LaunchConfiguration('use_nav2_rviz')
    start_localization = LaunchConfiguration('start_localization')
    database_path = LaunchConfiguration('database_path')
    scan_cloud_topic = LaunchConfiguration('scan_cloud_topic')
    odom_topic = LaunchConfiguration('odom_topic')
    start_unitree_wrapper = LaunchConfiguration('start_unitree_wrapper')

    nav2_params = PathJoinSubstitution([
        FindPackageShare('unitree_go2_nav_humble'), 'config', 'nav2_humble_params.yaml'
    ])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('use_nav2_rviz', default_value='false'),
        DeclareLaunchArgument('start_localization', default_value='true'),
        DeclareLaunchArgument('start_unitree_wrapper', default_value='true'),
        DeclareLaunchArgument(
            'database_path',
            default_value=PathJoinSubstitution([EnvironmentVariable('HOME'), '.ros', 'go2_rtabmap.db']),
        ),
        DeclareLaunchArgument('scan_cloud_topic', default_value='/utlidar/cloud_deskewed'),
        DeclareLaunchArgument('odom_topic', default_value='/utlidar/robot_odom'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('unitree_go2_nav_humble'), 'launch', 'localization_humble.launch.py'
            ])),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'use_rviz': 'false',
                'database_path': database_path,
                'scan_cloud_topic': scan_cloud_topic,
                'odom_topic': odom_topic,
            }.items(),
            condition=IfCondition(start_localization),
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('nav2_bringup'), 'launch', 'navigation_launch.py'
            ])),
            launch_arguments={
                'use_sim_time': use_sim_time,
                'params_file': nav2_params,
                'autostart': 'true',
            }.items(),
        ),

        Node(
            package='unitree_go2_nav_humble',
            executable='navToPose',
            name='nav_to_pose',
            output='screen',
        ),

        Node(
            package='unitree_go2_nav_humble',
            executable='high_level_ctrl',
            name='high_level_ctrl',
            output='screen',
            parameters=[{
                'control_period_ms': 20,
                'command_timeout_s': 0.5,
                'max_vx': 0.5,
                'max_vy': 0.2,
                'max_vyaw': 1.0,
                'sport_state_topic': 'sportmodestate',
                'sport_request_topic': '/api/sport/request',
                'nav_twist_topic': 'nav_twist',
            }],
            condition=IfCondition(start_unitree_wrapper),
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('nav2_bringup'), 'launch', 'rviz_launch.py'
            ])),
            condition=IfCondition(use_nav2_rviz),
        ),
    ])
