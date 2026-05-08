from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, SetLaunchConfiguration
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([

        DeclareLaunchArgument(
            name='use_sim_time',
            default_value='false',
            choices=['true', 'false'],
            description='Use simulation (Gazebo) clock if true'
        ),

        DeclareLaunchArgument(
            name='deskewing',
            default_value='false',
            choices=['true', 'false'],
            description='Enable lidar deskewing'
        ),

        DeclareLaunchArgument(
            name='use_rtabmapviz',
            default_value='true',
            choices=['true', 'false'],
            description='Start rtabmapviz node'
        ),

        DeclareLaunchArgument(
            name='use_map_rviz',
            default_value='true',
            choices=['true', 'false'],
            description='Open RVIZ for visualization'
        ),

        SetLaunchConfiguration(name='config_file',
                                value='mapping.rviz'),

        SetLaunchConfiguration(name='rvizconfig',
                                value=PathJoinSubstitution([
                                    FindPackageShare('unitree_go2_nav'),
                                    'config',
                                    LaunchConfiguration('config_file')
                                ])),

        # Convert GO2's 4D LiDAR point cloud to 2D LaserScan for Nav2 costmaps
        Node(
            package='pointcloud_to_laserscan',
            executable='pointcloud_to_laserscan_node',
            name='pointcloud_to_laserscan',
            remappings=[
                ('cloud', '/utlidar/cloud_deskewed'),
            ],
            parameters=[{
                'target_frame': 'utlidar_lidar',
                'transform_tolerance': 0.01,
                'min_height': -0.1,
                'max_height': 0.3,
                'angle_min': -3.14159,
                'angle_max': 3.14159,
                'angle_increment': 0.00872,
                'scan_time': 0.1,
                'range_min': 0.2,
                'range_max': 10.0,
                'use_inf': True,
                'inf_epsilon': 1.0,
            }],
        ),

        Node(
            package='rtabmap_slam',
            executable='rtabmap',
            output='screen',
            parameters=[{
                'frame_id': 'utlidar_lidar',
                'subscribe_depth': False,
                'subscribe_rgb': False,
                'subscribe_scan_cloud': True,
                'approx_sync': True,
                'wait_for_transform': 0.3,
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'sync_queue_size': 50,
                'topic_queue_size': 50,
            }],
            remappings=[
                ('scan_cloud', '/utlidar/cloud_deskewed'),
                ('odom', '/utlidar/robot_odom')
            ]
        ),

        Node(
            package='unitree_go2_nav',
            executable='odomTfPublisher',
            output='screen',
            remappings=[
                ('odom', '/utlidar/robot_odom')
            ],
        ),

        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=[
                '-d', LaunchConfiguration('rvizconfig')
            ],
            condition=IfCondition(LaunchConfiguration('use_map_rviz'))
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([
                    FindPackageShare('go2_description'),
                    'launch',
                    'load_go2.launch.py'
                ])
            ),
            launch_arguments=[
                ('use_rviz', 'false'),
            ],
        ),

    ])
