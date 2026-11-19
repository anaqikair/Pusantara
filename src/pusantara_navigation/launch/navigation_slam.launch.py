import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_dir = get_package_share_directory('pusantara_navigation')
    default_params = os.path.join(pkg_dir, 'config', 'nav2_params.yaml')

    params_file = LaunchConfiguration('params_file')

    # In SLAM mode, slam_toolbox publishes /map and map -> odom transform.
    # Therefore, map_server and amcl are omitted.
    lifecycle_nodes = [
        'planner_server',
        'controller_server',
        'bt_navigator',
        'behavior_server',
    ]

    return LaunchDescription([
        DeclareLaunchArgument(
            'params_file',
            default_value=default_params,
            description='Full path to Nav2 parameters file'
        ),

        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[params_file]
        ),

        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[params_file],
            remappings=[
                ('cmd_vel', '/cmd_vel')
            ]
        ),

        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[params_file]
        ),

        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[params_file]
        ),

        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[
                params_file,
                {
                    'autostart': True,
                    'node_names': lifecycle_nodes
                }
            ]
        ),
    ])
