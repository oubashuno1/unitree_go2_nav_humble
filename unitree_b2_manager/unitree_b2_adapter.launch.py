from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # Arguments
    sn_arg = DeclareLaunchArgument(
        'sn',
        default_value='',
        description='Device serial number'
    )

    # 1. The Robot Manager (Python script)
    # This node manages robot processes via MQTT configuration
    robot_manager_node = Node(
        package='unitree_b2_manager',
        executable='unitree_robot_manager.py',
        name='unitree_robot_manager',
        output='screen',
        parameters=[{
            'sn': LaunchConfiguration('sn'),
        }]
    )

    return LaunchDescription([
        sn_arg,
        robot_manager_node
    ])
