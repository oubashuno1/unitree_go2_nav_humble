from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_rviz = LaunchConfiguration('use_rviz')
    database_path = LaunchConfiguration('database_path')
    scan_cloud_topic = LaunchConfiguration('scan_cloud_topic')
    odom_topic = LaunchConfiguration('odom_topic')

    rtabmap_params = PathJoinSubstitution([
        FindPackageShare('unitree_go2_nav_humble'), 'config', 'rtabmap_humble.yaml'
    ])

    rviz_config = PathJoinSubstitution([
        FindPackageShare('unitree_go2_nav_humble'), 'config', 'mapping.rviz'
    ])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='false'),
        DeclareLaunchArgument(
            'database_path',
            default_value=PathJoinSubstitution([EnvironmentVariable('HOME'), '.ros', 'go2_rtabmap.db']),
        ),
        DeclareLaunchArgument('scan_cloud_topic', default_value='/utlidar/cloud_deskewed'),
        DeclareLaunchArgument('odom_topic', default_value='/utlidar/robot_odom'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('go2_description'), 'launch', 'load_go2.launch.py'
            ])),
            launch_arguments={
                'use_rviz': 'false',
                'use_jsp': 'jsp',
                'use_nav2_links': 'true',
                'fixed_frame': 'map',
            }.items(),
        ),

        Node(
            package='unitree_go2_nav_humble',
            executable='odomTfPublisher',
            name='odom_tf_publisher',
            output='screen',
            remappings=[('odom', odom_topic)],
        ),

        Node(
            package='rtabmap_slam',
            executable='rtabmap',
            name='rtabmap',
            output='screen',
            parameters=[
                rtabmap_params,
                {
                    'use_sim_time': use_sim_time,
                    'database_path': database_path,
                    'Mem/IncrementalMemory': 'false',
                    'Mem/InitWMWithAllNodes': 'true',
                },
            ],
            remappings=[
                ('scan_cloud', scan_cloud_topic),
                ('odom', odom_topic),
                ('map', '/map'),
            ],
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_config],
            condition=IfCondition(use_rviz),
        ),
    ])
