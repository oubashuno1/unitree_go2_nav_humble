from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time')
    enable_stair_detection = LaunchConfiguration('enable_stair_detection')
    rl_model_path = LaunchConfiguration('rl_model_path')
    odom_topic = LaunchConfiguration('odom_topic')

    # Default RL model path
    default_rl_model_path = PathJoinSubstitution([
        FindPackageShare('unitree_go2_nav_humble'), 'config', 'stairs.pt'
    ])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('enable_stair_detection', default_value='true'),
        DeclareLaunchArgument(
            'rl_model_path',
            default_value=default_rl_model_path,
            description='Path to the RL stair navigation model'
        ),
        DeclareLaunchArgument('odom_topic', default_value='/utlidar/robot_odom'),

        # Robot description from go2_description
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('go2_description'), 'launch', 'load_go2.launch.py'
            ])),
            launch_arguments={
                'use_rviz': 'false',
                'use_jsp': 'none',
                'use_nav2_links': 'true',
            }.items(),
        ),

        # TF publisher for odometry
        Node(
            package='unitree_go2_nav_humble',
            executable='odomTfPublisher',
            name='odom_tf_publisher',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
            }],
            remappings=[('odom', odom_topic)],
        ),

        # Stair detector node
        Node(
            package='unitree_go2_nav_humble',
            executable='stair_detector',
            name='stair_detector',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'enable_stair_detection': enable_stair_detection,
            }],
        ),

        # Navigation mode manager node
        Node(
            package='unitree_go2_nav_humble',
            executable='navigation_mode_manager',
            name='navigation_mode_manager',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
            }],
        ),

        # RL stair navigation script
        Node(
            package='unitree_go2_nav_humble',
            executable='rl_stair_navigation',
            name='rl_stair_navigation',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'model_path': rl_model_path,
            }],
        ),
    ])
